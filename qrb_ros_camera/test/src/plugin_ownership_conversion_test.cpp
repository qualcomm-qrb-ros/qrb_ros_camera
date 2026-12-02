// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

// Converted transport messages outlive the backend plugin that produced their frames
// (no vendor SDK, no camera, no ROS graph: rclcpp is not even initialised).
//
// CameraManager loads the real, separately built owned backend test plugin (the same
// qrb_camera/test/owned_backend.cpp, built as its own library for this package) through
// plugin_discovery from a manifest in a fresh mkdtemp() directory, opens it by its opaque
// serial and starts it; the plugin emits one owned image frame and one owned point cloud
// from two independent DmaBufferPool owners. While the plugin is loaded the frames are
// converted with the existing make_image() / make_pointcloud(); the frame structs and the
// transport messages are then released and only the converted lib_mem_dmabuf::DmaBuffer
// handles are retained. The device and the manager are destroyed and the plugin is proven
// unmapped (dl_iterate_phdr by file identity, and dlopen(RTLD_NOLOAD) whose probe handle is
// closed at once). With the plugin gone, the retained DmaBuffers are mapped through the
// transport API and the payload is verified in place (never copied into a ROS message);
// each fd must close exactly when its last DmaBuffer goes, and no fd may leak.
//
// Exit code: 0 passed, 1 failed, 77 skipped (no usable DMA heap; reported as skipped).
//
// Build: OWNED_BACKEND_LIBRARY must be the absolute path of the plugin library, which must
// NOT be linked into this executable. libqrb_camera and the camera_node library (which owns
// the make_image / make_pointcloud deleters) are linked, so they stay loaded.

#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <link.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "qrb_camera/camera_manager.hpp"
#include "qrb_camera/dma_buffer_pool.hpp"
#include "qrb_ros_camera/frame_conversion.hpp"

#ifndef OWNED_BACKEND_LIBRARY
#error "OWNED_BACKEND_LIBRARY must be the absolute path of the owned backend test plugin library"
#endif
// Must match the compile definitions of the plugin (owned_backend.cpp defaults).
#ifndef OWNED_BACKEND_CLASS
#define OWNED_BACKEND_CLASS OwnedBackend
#endif
#ifndef OWNED_BACKEND_NAME
#define OWNED_BACKEND_NAME "owned"
#endif
#ifndef OWNED_BACKEND_SERIAL
#define OWNED_BACKEND_SERIAL "001622070408"
#endif
#define OWNED_STR2_(x) #x
#define OWNED_STR_(x) OWNED_STR2_(x)

namespace
{
namespace fs = std::filesystem;

constexpr const char * kHeap = "/dev/dma_heap/system";
constexpr const char * kLibrary = OWNED_BACKEND_LIBRARY;
constexpr const char * kBackend = OWNED_BACKEND_NAME;
constexpr const char * kSerial = OWNED_BACKEND_SERIAL;
constexpr uint32_t kWidth = 64;
constexpr uint32_t kHeight = 8;
constexpr int64_t kStamp = 1000000000LL + 7 - 100;  // owned_backend now_ns() - 100

// Keep in sync with qrb_camera/test/owned_backend.cpp.
constexpr uint32_t kImageSeed = 0x3c;
constexpr uint32_t kCloudSeed = 0xa5;
constexpr std::size_t kCloudUsed = 16 * 12;
uint8_t pattern(uint32_t seed, std::size_t i)
{
  return static_cast<uint8_t>((i * 131u + (i >> 8) + seed * 7u) & 0xffu);
}

#define CHECK(cond, what) check((cond), what, __LINE__)
void check(bool ok, const std::string & what, int line)
{
  if (!ok) {
    throw std::runtime_error("line " + std::to_string(line) + ": " + what);
  }
}

// ---- file descriptors -------------------------------------------------------------------
int fd_count()
{
  DIR * dir = opendir("/proc/self/fd");
  if (dir == nullptr) {
    throw std::system_error(errno, std::generic_category(), "opendir /proc/self/fd");
  }
  int count = 0;
  while (readdir(dir) != nullptr) {
    ++count;
  }
  closedir(dir);
  return count;
}

bool fd_open(int fd)
{
  return fd >= 0 && fcntl(fd, F_GETFD) != -1;
}
bool fd_closed(int fd)
{
  return fd >= 0 && fcntl(fd, F_GETFD) == -1 && errno == EBADF;
}

bool is_dmabuf(int fd)
{
  char target[256] = {};
  const std::string link = "/proc/self/fd/" + std::to_string(fd);
  const ssize_t n = readlink(link.c_str(), target, sizeof(target) - 1);
  return n > 0 && std::strstr(target, "dmabuf") != nullptr;
}

// Maps the retained transport buffer through its own API, checks the pattern in place under
// a CPU sync (nothing is copied out), and unmaps it again.
void verify_dmabuf(lib_mem_dmabuf::DmaBuffer & buffer,
    std::size_t used,
    uint32_t seed,
    const char * what)
{
  CHECK(buffer.addr() == nullptr && buffer.map() && buffer.addr() != nullptr,
      std::string(what) + ": DmaBuffer::map failed");
  const auto * data = static_cast<const uint8_t *>(buffer.addr());
  const std::size_t size = static_cast<std::size_t>(buffer.size());
  std::size_t bad = size;
  const bool synced = buffer.sync_start();
  for (std::size_t i = 0; synced && i < size && bad == size; ++i) {
    if (data[i] != (i < used ? pattern(seed, i) : 0)) {
      bad = i;
    }
  }
  const bool ended = synced && buffer.sync_end();
  const bool unmapped = buffer.unmap();
  CHECK(synced && ended, std::string(what) + ": DmaBuffer sync failed");
  CHECK(unmapped, std::string(what) + ": DmaBuffer::unmap failed");
  CHECK(bad == size, std::string(what) + ": payload mismatch at byte " + std::to_string(bad));
}

// ---- loaded objects ---------------------------------------------------------------------
struct FileId
{
  dev_t dev;
  ino_t ino;
};

FileId file_id(const std::string & path)
{
  struct stat st
  {
  };
  if (::stat(path.c_str(), &st) != 0) {
    throw std::system_error(errno, std::generic_category(), "stat " + path);
  }
  return {st.st_dev, st.st_ino};
}

// True if an object with the identity of `path` is in the link map. Touches no reference count.
bool mapped_by_phdr(const std::string & path)
{
  struct Query
  {
    FileId id;
    bool found;
  } query{file_id(path), false};
  dl_iterate_phdr(
      [](dl_phdr_info * info, size_t, void * data) {
        auto * q = static_cast<Query *>(data);
        struct stat st
        {
        };
        if (info->dlpi_name != nullptr && info->dlpi_name[0] != '\0' &&
            ::stat(info->dlpi_name, &st) == 0 && st.st_dev == q->id.dev && st.st_ino == q->id.ino) {
          q->found = true;
          return 1;
        }
        return 0;
      },
      &query);
  return query.found;
}

// dlopen(RTLD_NOLOAD) never loads; a handle it returns is closed at once.
bool mapped_by_noload(const std::string & path)
{
  void * handle = dlopen(path.c_str(), RTLD_LAZY | RTLD_NOLOAD);
  if (handle == nullptr) {
    return false;
  }
  dlclose(handle);
  return true;
}

bool loaded_with_prefix(const char * prefix)
{
  struct Query
  {
    const char * prefix;
    bool found;
  } query{prefix, false};
  dl_iterate_phdr(
      [](dl_phdr_info * info, size_t, void * data) {
        auto * q = static_cast<Query *>(data);
        if (info->dlpi_name != nullptr &&
            fs::path(info->dlpi_name).filename().string().rfind(q->prefix, 0) == 0) {
          q->found = true;
          return 1;
        }
        return 0;
      },
      &query);
  return query.found;
}

// ---- scratch directory ------------------------------------------------------------------
// A fresh mkdtemp() directory. The destructor removes only the files and directories this
// object created, never anything else (no recursive removal).
class Scratch
{
public:
  Scratch()
  {
    std::string templ = (fs::temp_directory_path() / "qrb_ros_camera_ownership_XXXXXX").string();
    std::vector<char> buffer(templ.begin(), templ.end());
    buffer.push_back('\0');
    if (mkdtemp(buffer.data()) == nullptr) {
      throw std::system_error(errno, std::generic_category(), "mkdtemp " + templ);
    }
    root_ = buffer.data();
    dirs_.push_back(root_);
  }

  ~Scratch()
  {
    for (auto it = files_.rbegin(); it != files_.rend(); ++it) {
      ::unlink(it->c_str());
    }
    for (auto it = dirs_.rbegin(); it != dirs_.rend(); ++it) {
      ::rmdir(it->c_str());
    }
  }

  Scratch(const Scratch &) = delete;
  Scratch & operator=(const Scratch &) = delete;

  std::string mkdir(const std::string & name)
  {
    const std::string path = root_ + "/" + name;
    if (::mkdir(path.c_str(), 0700) != 0) {
      throw std::system_error(errno, std::generic_category(), "mkdir " + path);
    }
    dirs_.push_back(path);
    return path;
  }

  // Exclusive create: never follows or overwrites an existing entry.
  void write(const std::string & path, const std::string & text)
  {
    std::FILE * file = std::fopen(path.c_str(), "wx");
    if (file == nullptr) {
      throw std::system_error(errno, std::generic_category(), "create " + path);
    }
    files_.push_back(path);
    const bool ok = std::fwrite(text.data(), 1, text.size(), file) == text.size();
    if (std::fclose(file) != 0 || !ok) {
      throw std::runtime_error("write " + path);
    }
  }

private:
  std::string root_;
  std::vector<std::string> dirs_;
  std::vector<std::string> files_;
};

std::string yaml_quoted(const std::string & value)
{
  std::string out = "'";
  for (char c : value) {
    out += c == '\'' ? std::string("''") : std::string(1, c);
  }
  return out + "'";
}

std::string manifest()
{
  return std::string(
             "plugins:\n"
             "  - name: camera/") +
         OWNED_STR_(OWNED_BACKEND_CLASS) +
         "\n"
         "    class: owned_camera::" +
         OWNED_STR_(OWNED_BACKEND_CLASS) +
         "\n"
         "    base: qrb_camera::ICameraBackend\n"
         "    library: " +
         yaml_quoted(kLibrary) +
         "\n"
         "    domain: camera\n"
         "    backend: " +
         kBackend +
         "\n"
         "    origin: qcom\n"
         "    capabilities: []\n";
}

qrb_camera::CameraConfigure stream_config()
{
  qrb_camera::CameraConfigure c;
  c.serial_number = kSerial;
  c.dma_heap = kHeap;
  c.buffer_count = 2;
  c.stream_size = 1;
  c.stream_names = {"color"};
  c.stream_formats = {"rgb8"};
  c.stream_widths = {kWidth};
  c.stream_heights = {kHeight};
  c.stream_fps = {30};
  c.stream_type = {qrb_camera::StreamType::Track};
  return c;
}

int run()
{
  CHECK(fs::path(kLibrary).is_absolute() && fs::is_regular_file(kLibrary),
      std::string("owned backend test plugin not built at ") + kLibrary);
  CHECK(!mapped_by_phdr(kLibrary), "plugin is mapped before any load (linked into the test?)");
  CHECK(loaded_with_prefix("libqrb_camera.so"), "libqrb_camera.so is not a loaded shared object");

  Scratch scratch;
  const std::string plugins = scratch.mkdir("plugins");
  const std::string config = scratch.mkdir("config");
  scratch.write(plugins + "/owned.plugin.yaml", manifest());
  scratch.write(config + "/camera.config.yaml",
      std::string("domains:\n  camera:\n    backends: [") + kBackend + "]\n");
  ::setenv("PLUGIN_DISCOVERY_CONFIG_PATH", config.c_str(), 1);
  ::unsetenv("PLUGIN_DISCOVERY_BACKEND_CAMERA");
  ::unsetenv("PLUGIN_DISCOVERY_PATH");

  const auto layout = qrb_camera::image_layout(kWidth, kHeight, "rgb8");
  const std::size_t image_used = static_cast<std::size_t>(layout.stride) * kHeight;
  const int baseline_fds = fd_count();

  // Only these survive the unload.
  std::shared_ptr<lib_mem_dmabuf::DmaBuffer> image_buffer;
  std::shared_ptr<lib_mem_dmabuf::DmaBuffer> cloud_buffer;
  int image_fd = -1;
  int cloud_fd = -1;
  {
    qrb_camera::CameraManager manager({kBackend}, {plugins});
    CHECK((manager.loaded_backends() == std::vector<std::string>{kBackend}),
        "owned backend not loaded through plugin_discovery");
    CHECK(mapped_by_phdr(kLibrary) && mapped_by_noload(kLibrary),
        "loaded plugin not detected (unload detection would be meaningless)");
    const int index = manager.create_camera(std::string(kSerial), kBackend);
    CHECK(index >= 0, "create_camera(serial) failed");
    auto cfg = stream_config();
    CHECK(manager.set_camera_parameter(index, cfg), "set_camera_parameter");

    std::vector<std::unique_ptr<qrb_camera::CameraFrame>> frames;
    std::vector<qrb_camera::CameraPointCloud> clouds;
    CHECK(manager.register_callback(index,
              [&frames](
                  std::unique_ptr<qrb_camera::CameraFrame> f) { frames.push_back(std::move(f)); }),
        "register_callback");
    qrb_camera::CameraDataCallbacks callbacks;
    callbacks.pointcloud = [&clouds](
                               const qrb_camera::CameraPointCloud & c) { clouds.push_back(c); };
    CHECK(manager.register_data_callbacks(index, std::move(callbacks)), "register_data_callbacks");
    CHECK(manager.start_camera(index), "start_camera (plugin init/emit) failed");
    CHECK(frames.size() == 1 && frames[0] != nullptr && frames[0]->buffer_owner &&
              frames[0]->intrinsics,
        "owned image frame not delivered once");
    CHECK(clouds.size() == 1 && clouds[0].buffer_owner, "owned point cloud not delivered once");
    image_fd = frames[0]->fd;
    cloud_fd = clouds[0].fd;
    CHECK(image_fd != cloud_fd && is_dmabuf(image_fd) && is_dmabuf(cloud_fd),
        "image and cloud are not independent dma-bufs");

    // Convert while the plugin is still loaded, exactly as the camera node does.
    auto image = qrb_ros::camera::make_image(*frames[0], "owned_optical_frame", 0);
    CHECK(image && image->dmabuf && image->dmabuf->fd() == image_fd &&
              static_cast<uint64_t>(image->dmabuf->size()) == layout.size &&
              image->width == static_cast<int>(kWidth) &&
              image->height == static_cast<int>(kHeight) && image->encoding == "rgb8" &&
              image->header.frame_id == "owned_optical_frame" &&
              image->header.stamp.sec == kStamp / 1000000000LL &&
              image->header.stamp.nanosec == static_cast<uint32_t>(kStamp % 1000000000LL),
        "make_image result mismatch");
    auto cloud = qrb_ros::camera::make_pointcloud(clouds[0], "owned_points", 0);
    CHECK(cloud && cloud->data_fd && cloud->data_fd->fd() == cloud_fd &&
              static_cast<std::size_t>(cloud->data_fd->size()) == kCloudUsed &&
              cloud->width == 16 && cloud->height == 1 && cloud->point_step == 12 &&
              cloud->row_step == kCloudUsed && cloud->fields.size() == 3 &&
              cloud->header.frame_id == "owned_points" &&
              cloud->header.stamp.nanosec == static_cast<uint32_t>(kStamp % 1000000000LL),
        "make_pointcloud result mismatch");
    const auto info = qrb_ros::camera::make_camera_info(*frames[0]->intrinsics);
    CHECK(info.width == kWidth && info.height == kHeight && info.k[2] == 31.5 && info.d.size() == 5,
        "make_camera_info result mismatch");

    // Retain only the converted transport buffers; drop the frame structs and messages.
    image_buffer = image->dmabuf;
    cloud_buffer = cloud->data_fd;
    image.reset();
    cloud.reset();
    frames.clear();
    clouds.clear();
    CHECK(image_buffer.use_count() == 1 && cloud_buffer.use_count() == 1,
        "unexpected extra owners of the converted buffers");
    CHECK(fd_open(image_fd) && fd_open(cloud_fd), "releasing frame structs closed a fd");

    CHECK(manager.destroy_camera(index), "destroy_camera");
    CHECK(fd_open(image_fd) && fd_open(cloud_fd), "device destruction closed a retained fd");
  }  // ~CameraManager: backend object, ClassLoader, dlclose

  CHECK(!mapped_by_phdr(kLibrary) && !mapped_by_noload(kLibrary),
      "plugin still mapped after ~CameraManager (STB_GNU_UNIQUE symbols? build it with "
      "-fno-gnu-unique; check with readelf --dyn-syms | grep UNIQUE)");
  CHECK(loaded_with_prefix("libqrb_camera.so"), "libqrb_camera.so was unloaded");

  // The plugin's code is gone: only core, camera_node, lib_mem_dmabuf and test code run.
  CHECK(fd_open(image_fd) && is_dmabuf(image_fd) && image_buffer->fd() == image_fd &&
            fd_open(cloud_fd) && is_dmabuf(cloud_fd) && cloud_buffer->fd() == cloud_fd,
      "retained DmaBuffer fd invalid after unload");
  verify_dmabuf(*image_buffer, image_used, kImageSeed, "image DmaBuffer after unload");
  verify_dmabuf(*cloud_buffer, kCloudUsed, kCloudSeed, "cloud DmaBuffer after unload");

  image_buffer.reset();  // camera_node deleter -> last core lease -> core pool state
  CHECK(fd_closed(image_fd), "image fd not closed by its last DmaBuffer");
  CHECK(fd_open(cloud_fd), "image release closed the independent cloud fd");
  cloud_buffer.reset();
  CHECK(fd_closed(cloud_fd), "cloud fd not closed by its last DmaBuffer");
  CHECK(fd_count() == baseline_fds, "fd leak: " + std::to_string(fd_count() - baseline_fds));
  CHECK(!mapped_by_phdr(kLibrary), "plugin reloaded");

  std::cout << "PASS: plugin dispatch, make_image/make_pointcloud before unload, converted "
               "DmaBuffers retained across a real plugin unload, payload verified in place, "
               "last-owner fd closure, no fd leak\n";
  return 0;
}
}  // namespace

int main()
{
  if (access(kHeap, R_OK | W_OK) != 0) {
    std::cout << "SKIP: " << kHeap << " unavailable (" << std::strerror(errno)
              << "); plugin ownership conversion not tested\n";
    return 77;
  }
  try {
    return run();
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
