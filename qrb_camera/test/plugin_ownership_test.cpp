/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// Frames outlive the backend plugin that produced them (no vendor SDK, no ROS).
//
// CameraManager loads the real, separately built owned_backend plugin (owned_backend.cpp)
// through plugin_discovery from a manifest in a fresh mkdtemp() directory, opens its camera
// by the opaque serial that probe() reported, and starts it: the plugin emits one owned
// image frame (DmaBufferPool lease + make_intrinsics owner) and one owned point cloud (lease
// of an independent pool) through the listeners. The test retains the image lease, the cloud
// lease and the intrinsics, destroys the device and the manager, and proves the plugin is
// really unmapped (dl_iterate_phdr by file identity, and dlopen(RTLD_NOLOAD) whose probe
// handle is closed at once, so nothing keeps it alive). libqrb_camera stays loaded (linked).
// Then, with the plugin gone, it verifies the retained fds and data, releases the owners and
// checks that each fd closes exactly when its last owner goes, and that no fd leaked.
//
// Exit code: 0 passed, 1 failed, 77 skipped (no usable DMA heap; reported as skipped).
//
// Build: OWNED_BACKEND_LIBRARY must be the absolute path of the plugin library, which must
// NOT be linked into this executable (see the CMake wiring of the owned backend plugin).

#include <dirent.h>
#include <dlfcn.h>
#include <elf.h>
#include <fcntl.h>
#include <link.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "qrb_camera/camera_manager.hpp"
#include "qrb_camera/dma_buffer_pool.hpp"

#ifndef OWNED_BACKEND_LIBRARY
#error "OWNED_BACKEND_LIBRARY must be the absolute path of the owned backend plugin library"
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

// Keep in sync with owned_backend.cpp.
constexpr uint32_t kImageSeed = 0x3c;
constexpr uint32_t kCloudSeed = 0xa5;
constexpr std::size_t kCloudUsed = 16 * 12;
constexpr std::size_t kCloudBytes = 4096;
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

void dma_sync(int fd, uint64_t flags, const char * what)
{
  dma_buf_sync sync{};
  sync.flags = flags;
  int result;
  do {
    result = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
  } while (result < 0 && errno == EINTR);
  CHECK(result == 0, std::string("DMA-BUF sync: ") + what);
}

// Checks the pattern in place (nothing is copied out of the buffer) under a CPU READ sync.
void verify_pattern(int fd,
    const uint8_t * data,
    std::size_t used,
    std::size_t size,
    uint32_t seed,
    const char * what)
{
  dma_sync(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ, what);
  std::size_t bad = size;
  for (std::size_t i = 0; i < used && bad == size; ++i) {
    if (data[i] != pattern(seed, i)) {
      bad = i;
    }
  }
  for (std::size_t i = used; i < size && bad == size; ++i) {
    if (data[i] != 0) {
      bad = i;
    }  // write_cpu zeroes the rest of the allocation
  }
  dma_sync(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ, what);
  CHECK(bad == size, std::string(what) + ": payload mismatch at byte " + std::to_string(bad));
}

// The retained data pointer and the retained fd are the same memory: map the fd once more,
// read-only, compare in place and unmap again.
void verify_fd_matches_data(int fd, const uint8_t * data, std::size_t size, const char * what)
{
  void * view = mmap(nullptr, size, PROT_READ, MAP_SHARED, fd, 0);
  CHECK(view != MAP_FAILED, std::string(what) + ": mmap of the retained fd failed");
  dma_sync(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ, what);
  const bool same = std::memcmp(view, data, size) == 0;
  dma_sync(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ, what);
  munmap(view, size);
  CHECK(same, std::string(what) + ": retained fd and data pointer differ");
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

// True if an object with the identity of `path` is in the link map. Does not touch any
// reference count.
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

// dlopen(RTLD_NOLOAD) never loads; a handle it returns is closed at once, so the probe does
// not keep the library alive.
bool mapped_by_noload(const std::string & path)
{
  void * handle = dlopen(path.c_str(), RTLD_LAZY | RTLD_NOLOAD);
  if (handle == nullptr) {
    return false;
  }
  dlclose(handle);
  return true;
}

bool core_mapped()
{
  bool found = false;
  dl_iterate_phdr(
      [](dl_phdr_info * info, size_t, void * data) {
        if (info->dlpi_name != nullptr &&
            fs::path(info->dlpi_name).filename().string().rfind("libqrb_camera.so", 0) == 0) {
          *static_cast<bool *>(data) = true;
          return 1;
        }
        return 0;
      },
      &found);
  return found;
}

// Diagnostic only: STB_GNU_UNIQUE symbols make glibc ignore dlclose() for good.
std::string gnu_unique_report(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  const std::vector<char> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  Elf64_Ehdr eh{};
  if (b.size() < sizeof(eh)) {
    return "unreadable ELF";
  }
  std::memcpy(&eh, b.data(), sizeof(eh));
  if (std::memcmp(eh.e_ident, ELFMAG, SELFMAG) != 0 || eh.e_ident[EI_CLASS] != ELFCLASS64 ||
      eh.e_shoff == 0 ||
      eh.e_shoff + static_cast<uint64_t>(eh.e_shnum) * sizeof(Elf64_Shdr) > b.size()) {
    return "not a parsable ELF64 file";
  }
  std::size_t unique = 0;
  for (unsigned s = 0; s < eh.e_shnum; ++s) {
    Elf64_Shdr sh{};
    std::memcpy(&sh, b.data() + eh.e_shoff + s * sizeof(Elf64_Shdr), sizeof(sh));
    if (sh.sh_type != SHT_DYNSYM || sh.sh_entsize != sizeof(Elf64_Sym) ||
        sh.sh_offset + sh.sh_size > b.size()) {
      continue;
    }
    for (uint64_t off = 0; off + sizeof(Elf64_Sym) <= sh.sh_size; off += sizeof(Elf64_Sym)) {
      Elf64_Sym sym{};
      std::memcpy(&sym, b.data() + sh.sh_offset + off, sizeof(sym));
      if (ELF64_ST_BIND(sym.st_info) == STB_GNU_UNIQUE) {
        ++unique;
      }
    }
  }
  return std::to_string(unique) + " STB_GNU_UNIQUE dynamic symbol(s)" +
         (unique ? " (build the plugin with -fno-gnu-unique)" : "");
}

// ---- scratch directory ------------------------------------------------------------------
// A fresh mkdtemp() directory. The destructor removes only the files and directories this
// object created, never anything else (no recursive removal).
class Scratch
{
public:
  Scratch()
  {
    std::string templ = (fs::temp_directory_path() / "qrb_camera_ownership_XXXXXX").string();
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
      std::string("owned backend plugin not built at ") + kLibrary);
  CHECK(!mapped_by_phdr(kLibrary), "plugin is mapped before any load (linked into the test?)");
  CHECK(core_mapped(), "libqrb_camera.so is not a loaded shared object");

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

  // Retained across the unload. The frame structs are retained too, until released below.
  std::vector<std::unique_ptr<qrb_camera::CameraFrame>> frames;
  std::vector<qrb_camera::CameraPointCloud> clouds;
  std::shared_ptr<void> image_owner;
  std::shared_ptr<void> cloud_owner;
  std::shared_ptr<const qrb_camera::CameraIntrinsicParam> intrinsics;
  int image_fd = -1;
  int cloud_fd = -1;
  const uint8_t * image_data = nullptr;
  {
    qrb_camera::CameraManager manager({kBackend}, {plugins});
    CHECK((manager.loaded_backends() == std::vector<std::string>{kBackend}),
        "owned backend not loaded through plugin_discovery");
    CHECK(mapped_by_phdr(kLibrary) && mapped_by_noload(kLibrary),
        "loaded plugin not detected (unload detection would be meaningless)");
    const auto cameras = manager.list_cameras();
    CHECK(cameras.size() == 1 && cameras[0].backend == kBackend && cameras[0].id == kSerial,
        "probe did not report the opaque serial");
    // The id is opaque: its numeric reading ("1622070408", no leading zeros) is a different,
    // unreported id.
    const std::string serial = kSerial;
    if (serial.size() > 1 && serial[0] == '0' && serial.size() <= 19 &&
        serial.find_first_not_of("0123456789") == std::string::npos &&
        std::stoull(serial) <= UINT32_MAX) {
      CHECK(manager.create_camera(static_cast<uint32_t>(std::stoull(serial)), kBackend) == -1,
          "serial was interpreted as a number");
    }
    const int index = manager.create_camera(std::string(kSerial), kBackend);
    CHECK(index >= 0, "create_camera(serial) failed");
    auto cfg = stream_config();
    CHECK(manager.set_camera_parameter(index, cfg), "set_camera_parameter");
    CHECK(manager.register_callback(index,
              [&frames](
                  std::unique_ptr<qrb_camera::CameraFrame> f) { frames.push_back(std::move(f)); }),
        "register_callback");
    qrb_camera::CameraDataCallbacks callbacks;
    callbacks.pointcloud = [&clouds](
                               const qrb_camera::CameraPointCloud & c) { clouds.push_back(c); };
    CHECK(manager.register_data_callbacks(index, std::move(callbacks)), "register_data_callbacks");
    CHECK(manager.start_camera(index), "start_camera (plugin init/emit) failed");

    CHECK(frames.size() == 1 && frames[0] != nullptr, "owned image frame not delivered once");
    CHECK(clouds.size() == 1, "owned point cloud not delivered once");
    const auto & f = *frames[0];
    CHECK(f.stream_name == "color" && f.format == "rgb8" && f.width == kWidth &&
              f.height == kHeight && f.stride == layout.stride && f.slice == layout.slice &&
              f.size == layout.size && f.frame_id == 1 && f.timestamp == kStamp,
        "owned frame metadata mismatch");
    CHECK(f.buffer_owner && f.intrinsics && f.data != nullptr && fd_open(f.fd) && is_dmabuf(f.fd),
        "owned frame lacks its lease, intrinsics or dma-buf");
    const auto & c = clouds[0];
    CHECK(c.buffer_owner && fd_open(c.fd) && is_dmabuf(c.fd) && c.size == kCloudBytes &&
              c.width == 16 && c.height == 1 && c.point_step == 12 && c.row_step == kCloudUsed &&
              c.stamp.timestamp == kStamp,
        "owned point cloud mismatch");
    CHECK(f.fd != c.fd && f.buffer_owner != c.buffer_owner, "image and cloud share an owner");

    image_owner = f.buffer_owner;
    cloud_owner = c.buffer_owner;
    intrinsics = f.intrinsics;
    image_fd = f.fd;
    cloud_fd = c.fd;
    image_data = f.data;
    // The plugin kept nothing: only the delivered struct and the retained copy.
    CHECK(
        image_owner.use_count() == 2 && cloud_owner.use_count() == 2 && intrinsics.use_count() == 2,
        "plugin or manager retained a frame owner");

    CHECK(manager.destroy_camera(index), "destroy_camera");
    CHECK(fd_open(image_fd) && fd_open(cloud_fd), "device destruction closed a retained fd");
    CHECK(mapped_by_phdr(kLibrary), "plugin unmapped while its backend object is alive");
  }  // ~CameraManager: backend object, ClassLoader, dlclose

  if (mapped_by_phdr(kLibrary) || mapped_by_noload(kLibrary)) {
    throw std::runtime_error(
        std::string("plugin still mapped after ~CameraManager: ") + gnu_unique_report(kLibrary));
  }
  CHECK(core_mapped(), "libqrb_camera.so was unloaded");

  // The plugin's code is gone; everything below only runs core and test code.
  CHECK(frames.size() == 1 && frames[0]->buffer_owner == image_owner &&
            frames[0]->data == image_data && frames[0]->fd == image_fd,
      "retained frame struct changed");
  CHECK(fd_open(image_fd) && is_dmabuf(image_fd) && fd_open(cloud_fd) && is_dmabuf(cloud_fd),
      "retained fd invalid after unload");
  verify_pattern(image_fd, image_data, image_used, layout.size, kImageSeed, "image after unload");
  verify_fd_matches_data(image_fd, image_data, layout.size, "image after unload");
  {
    void * view = mmap(nullptr, kCloudBytes, PROT_READ, MAP_SHARED, cloud_fd, 0);
    CHECK(view != MAP_FAILED, "mmap of the retained cloud fd failed");
    try {
      verify_pattern(cloud_fd, static_cast<const uint8_t *>(view), kCloudUsed, kCloudBytes,
          kCloudSeed, "cloud after unload");
    } catch (...) {
      munmap(view, kCloudBytes);
      throw;
    }
    munmap(view, kCloudBytes);
  }
  CHECK(intrinsics->width == kWidth && intrinsics->height == kHeight &&
            intrinsics->distortion_model == "plumb_bob_owned_by_core_not_by_the_plugin" &&
            (intrinsics->distortion_params == std::vector<double>{0.1, 0.2, 0.3, 0.4, 0.5}) &&
            intrinsics->camera_matrix[0] == 150 && intrinsics->camera_matrix[2] == 31.5 &&
            intrinsics->camera_matrix[8] == 1,
      "retained intrinsics corrupted after unload");

  // Release the frame structs: the retained owners alone keep the buffers.
  frames.clear();
  clouds.clear();
  CHECK(image_owner.use_count() == 1 && cloud_owner.use_count() == 1 && intrinsics.use_count() == 1,
      "unexpected extra owners after releasing the frame structs");
  CHECK(fd_open(image_fd) && fd_open(cloud_fd), "releasing the frame structs closed a fd");

  image_owner.reset();  // last image owner: core deleter, core pool state
  CHECK(fd_closed(image_fd), "image fd not closed by its last owner");
  CHECK(fd_open(cloud_fd), "image release closed the independent cloud fd");
  intrinsics.reset();  // core control block from make_intrinsics
  cloud_owner.reset();
  CHECK(fd_closed(cloud_fd), "cloud fd not closed by its last owner");
  CHECK(fd_count() == baseline_fds, "fd leak: " + std::to_string(fd_count() - baseline_fds));
  CHECK(core_mapped() && !mapped_by_phdr(kLibrary), "unexpected load state at the end");

  std::cout << "PASS: plugin dispatch, opaque serial, image/cloud/intrinsics retained across "
               "a real plugin unload, fd/data verified, last-owner fd closure, no fd leak\n";
  return 0;
}
}  // namespace

int main()
{
  if (access(kHeap, R_OK | W_OK) != 0) {
    std::cout << "SKIP: " << kHeap << " unavailable (" << std::strerror(errno)
              << "); plugin ownership not tested\n";
    return 77;
  }
  try {
    return run();
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
