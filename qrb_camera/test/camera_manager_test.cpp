/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// CameraManager on fake backends (no vendor SDK, no ROS): backend selection by
// configuration, manual override, failure without fallback, camera ids, the camera
// lifecycle, configuration validation, stop/teardown failures, and destruction order.
//
// Each case writes manifests (pointing at the fake backend libraries) and a configuration
// into a temporary directory. Run: camera_manager_test   (exit code 0 = all passed)

#include "qrb_camera/camera_manager.hpp"

#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "fake_events.hpp"

#ifndef FAKE_BACKEND_DIR
#error "FAKE_BACKEND_DIR must point at the directory of the fake backend libraries"
#endif

namespace fs = std::filesystem;
using qrb_camera::CameraManager;

namespace
{
int g_failures = 0;
int g_checks = 0;
std::string g_case;

#define CHECK(cond) check((cond), #cond, __LINE__)

void check(bool ok, const char * text, int line)
{
  ++g_checks;
  if (!ok) {
    ++g_failures;
    std::cerr << "FAIL  [" << g_case << "] line " << line << ": " << text << std::endl;
  }
}

struct FakePlugin
{
  const char * cls;
  const char * backend;
  const char * capabilities;
};

const FakePlugin kPlugins[] = {
    {"FakeA", "fake_a", ""},
    {"FakeB", "fake_b", ""},
    {"FakeAny", "fake_any", "unlisted_ids"},
    {"FakeAbi", "fake_abi", ""},
    {"FakeOld", "fake_old", ""},
};

// A scratch directory with plugins/ (manifests) and config/ (platform tier).
class Sandbox
{
public:
  Sandbox()
  {
    std::string pattern = (fs::temp_directory_path() / "qrb_camera_test_XXXXXX").string();
    const char * created = ::mkdtemp(pattern.data());
    if (created == nullptr) {
      throw std::runtime_error("cannot create camera test scratch directory");
    }
    root_ = created;
    fs::create_directories(root_ / "config");
    write_manifests(root_ / "plugins", kPlugins, std::size(kPlugins));
    ::setenv("PLUGIN_DISCOVERY_CONFIG_PATH", (root_ / "config").c_str(), 1);
  }

  // Manifests of `count` fake plugins into `dir`.
  static void write_manifests(const fs::path & dir, const FakePlugin * plugins, size_t count)
  {
    fs::create_directories(dir);
    for (size_t i = 0; i < count; ++i) {
      const auto & p = plugins[i];
      std::ofstream(dir / (std::string(p.cls) + ".plugin.yaml"))
          << "plugins:\n"
             "  - name: camera/"
          << p.cls
          << "\n"
             "    class: fake_camera::"
          << p.cls
          << "\n"
             "    base: qrb_camera::ICameraBackend\n"
             "    library: "
          << (fs::path(FAKE_BACKEND_DIR) / ("libfake_backend_" + std::string(p.cls) + ".so"))
                 .string()
          << "\n"
             "    domain: camera\n"
             "    backend: "
          << p.backend
          << "\n"
             "    origin: qcom\n"
             "    capabilities: ["
          << p.capabilities << "]\n";
    }
  }

  const fs::path & root() const { return root_; }

  ~Sandbox()
  {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }

  // The platform configuration: camera backends in this order.
  void configure(const std::string & backends)
  {
    std::ofstream(root_ / "config" / "camera.config.yaml")
        << "domains:\n  camera:\n    backends: [" << backends << "]\n";
  }

  std::vector<std::string> plugin_paths() const { return {(root_ / "plugins").string()}; }

private:
  fs::path root_;
};

void clear_env()
{
  for (const char * name : {"FAKE_A", "FAKE_B", "FAKE_ANY", "FAKE_ABI", "FAKE_OLD"}) {
    for (const char * knob :
        {"PROBE", "DEVICES", "OPEN", "INIT", "START", "ERROR", "STOP", "REMOVE"}) {
      ::unsetenv((std::string("FAKE_CAMERA_") + name + "_" + knob).c_str());
    }
  }
  ::unsetenv("PLUGIN_DISCOVERY_BACKEND_CAMERA");
  ::unsetenv("PLUGIN_DISCOVERY_PATH");
  fake_events::take();
}

void set_env(const std::string & name, const std::string & value)
{
  ::setenv(name.c_str(), value.c_str(), 1);
}

qrb_camera::CameraConfigure one_stream(uint32_t width = 1280, uint32_t height = 720)
{
  qrb_camera::CameraConfigure c;
  c.stream_size = 1;
  c.stream_names = {"stream1"};
  c.stream_formats = {"nv12"};
  c.stream_widths = {width};
  c.stream_heights = {height};
  c.stream_fps = {30};
  c.stream_type = {qrb_camera::StreamType::Track};
  return c;
}

qrb_camera::CameraConfigure two_streams()
{
  auto c = one_stream();
  c.stream_size = 2;
  c.stream_names.push_back("stream2");
  c.stream_formats.push_back("nv12");
  c.stream_widths.push_back(640);
  c.stream_heights.push_back(480);
  c.stream_fps.push_back(15);
  c.stream_type.push_back(qrb_camera::StreamType::Snapshot);
  return c;
}

// Records "<label> dtor" when the last copy of a callback goes, i.e. when the manager
// destroys the listener holding it.
struct Sentinel
{
  explicit Sentinel(std::string l) : label(std::move(l)) {}
  ~Sentinel() { fake_events::record(label + " dtor"); }
  std::string label;
};

qrb_camera::ImageCallback sentinel_callback(const std::string & label, int * frames = nullptr)
{
  auto sentinel = std::make_shared<Sentinel>(label);
  return [sentinel, frames](std::unique_ptr<qrb_camera::CameraFrame>) {
    if (frames != nullptr) {
      ++*frames;
    }
  };
}

size_t index_of(const std::vector<std::string> & events, const std::string & event)
{
  return static_cast<size_t>(std::find(events.begin(), events.end(), event) - events.begin());
}

bool contains(const std::vector<std::string> & events, const std::string & event)
{
  return index_of(events, event) < events.size();
}

size_t count(const std::vector<std::string> & events, const std::string & event)
{
  return static_cast<size_t>(std::count(events.begin(), events.end(), event));
}

// ---------------------------------------------------------------------------------------

void default_is_first_configured()
{
  Sandbox box;
  box.configure("fake_b, fake_a");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.default_backend() == "fake_b");
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_b", "fake_a"}));

  const int b5 = m.create_camera(5);
  CHECK(b5 >= 0);
  CHECK(m.camera_backend(b5) == "fake_b");
  CHECK(m.create_camera(0) == -1);  // the default does not report 0: no fallback
  const int a0 = m.create_camera(0, "fake_a");
  CHECK(a0 >= 0);
  CHECK(m.camera_backend(a0) == "fake_a");
  CHECK(m.create_camera(0, "fake_a") == -1);        // already exists
  CHECK(m.create_camera(7, "fake_a") == -1);        // not reported
  CHECK(m.create_camera(0, "camera/FakeA") == -1);  // plugin name works too, but exists

  const auto cams = m.list_cameras();
  CHECK(cams.size() == 3);  // fake_b: 5, fake_a: 0, 1
  CHECK(!cams.empty() && cams[0].backend == "fake_b" && cams[0].id == "5");
}

void config_lists_only_some()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
  CHECK(m.create_camera(5, "fake_b") == -1);  // installed, not listed: not loaded
  const auto events = fake_events::take();
  CHECK(!contains(events, "fake_b backend ctor"));  // never even created
}

void default_unsupported_fails()
{
  Sandbox box;
  box.configure("fake_a, fake_b");
  set_env("FAKE_CAMERA_FAKE_A_PROBE", "unsupported");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.default_backend() == "fake_a");
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_b"}));
  CHECK(m.create_camera(5) == -1);           // the default is not loaded: no fallback
  CHECK(m.create_camera(5, "fake_b") >= 0);  // naming it works
}

void default_fault_or_throw_fails()
{
  for (const char * mode : {"fault", "throw"}) {
    clear_env();
    Sandbox box;
    box.configure("fake_a, fake_b");
    set_env("FAKE_CAMERA_FAKE_A_PROBE", mode);
    CameraManager m({}, box.plugin_paths());
    CHECK(m.create_camera(0) == -1);
    CHECK(m.create_camera(5, "fake_b") >= 0);
  }
}

void default_missing_fails()
{
  Sandbox box;
  box.configure("ghost, fake_a");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.default_backend() == "ghost");
  CHECK(m.create_camera(0) == -1);
  CHECK(m.create_camera(0, "fake_a") >= 0);
}

void default_incompatible_fails()
{
  Sandbox box;
  box.configure("fake_abi, fake_a");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.default_backend() == "fake_abi");
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
  CHECK(m.create_camera(0) == -1);
  const auto events = fake_events::take();
  CHECK(!contains(events, "fake_abi backend ctor"));  // rejected before any object exists
}

void old_interface_is_rejected()
{
  Sandbox box;
  box.configure("fake_old, fake_a");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.default_backend() == "fake_old");
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
  CHECK(m.create_camera(0) == -1);
  CHECK(m.create_camera(0, "fake_a") >= 0);
  CHECK(!contains(fake_events::take(), "fake_old backend ctor"));
}

void opaque_device_ids()
{
  Sandbox box;
  box.configure("fake_a, fake_b");
  set_env("FAKE_CAMERA_FAKE_A_DEVICES", "serial-A,0007,7");
  set_env("FAKE_CAMERA_FAKE_B_DEVICES", "serial-A");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.create_camera(std::string{}) == -1);
  CHECK(m.create_camera("missing") == -1);
  const int a = m.create_camera("serial-A");
  CHECK(a >= 0);
  CHECK(m.create_camera("serial-A", "camera/FakeA") == -1);
  CHECK(m.create_camera("serial-A", "fake_b") >= 0);  // same id, independent backend
  CHECK(m.create_camera("0007") >= 0);                // exact opaque spelling is not normalized
  CHECK(m.create_camera(7) >= 0);
  CHECK(m.create_camera("7") == -1);  // numeric and string overload share duplicate checks
  CHECK(m.destroy_camera(a));
  CHECK(m.create_camera("serial-A") >= 0);
  CHECK(contains(fake_events::take(), "fake_a open serial-A"));
}

void data_callbacks_and_error_teardown()
{
  Sandbox box;
  box.configure("fake_a");
  set_env("FAKE_CAMERA_FAKE_A_ERROR", "on");
  int images = 0, motion = 0, pose = 0, metadata = 0, info = 0, clouds = 0, errors = 0;
  CameraManager m({}, box.plugin_paths());
  const int i = m.create_camera(0);
  auto cfg = one_stream(640, 480);
  cfg.serial_number = "serial-A";
  cfg.dma_heap = "/test/heap";
  cfg.buffer_count = 3;
  cfg.stream_sources = {"color"};
  cfg.realsense.enable_accel = true;
  CHECK(m.set_camera_parameter(i, cfg));
  CHECK(!m.register_callback(i, {}));
  CHECK(!m.register_data_callbacks(i, {}));
  CHECK(m.register_callback(i, [](std::unique_ptr<qrb_camera::CameraFrame>) {
    throw std::runtime_error("test consumer failure");
  }));
  CHECK(m.register_callback(i, [&](std::unique_ptr<qrb_camera::CameraFrame>) { ++images; }));
  qrb_camera::CameraDataCallbacks throwing;
  throwing.motion = [](const qrb_camera::CameraMotion &) { throw 1; };
  CHECK(m.register_data_callbacks(i, throwing));
  qrb_camera::CameraDataCallbacks callbacks;
  callbacks.motion = [&](const qrb_camera::CameraMotion &) { ++motion; };
  callbacks.pose = [&](const qrb_camera::CameraPose &) { ++pose; };
  callbacks.metadata = [&](const qrb_camera::CameraMetadata &) { ++metadata; };
  callbacks.device_info = [&](const qrb_camera::CameraDeviceInfo &) { ++info; };
  callbacks.pointcloud = [&](const qrb_camera::CameraPointCloud &) { ++clouds; };
  callbacks.error = [&] { ++errors; };
  CHECK(m.register_data_callbacks(i, callbacks));
  CHECK(m.start_camera(i));
  CHECK(images == 1 && motion == 1 && pose == 1 && metadata == 1 && info == 1 && clouds == 1 &&
        errors == 1);
  auto events = fake_events::take();
  CHECK(contains(events, "fake_a param serial=serial-A heap=/test/heap buffers=3 accel=1"));
  CHECK(contains(events, "fake_a stream stream1 source=color"));
  m.stop_camera(i);  // working was cleared by the error: teardown must still run
  CHECK(contains(fake_events::take(), "fake_a stop 0"));
  CHECK(m.destroy_camera(i));
}

void manual_replaces_configuration()
{
  Sandbox box;
  box.configure("fake_b, fake_a");
  {
    CameraManager m({"fake_a"}, box.plugin_paths());
    CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
    CHECK(m.default_backend() == "fake_a");
    CHECK(m.create_camera(0) >= 0);
  }
  set_env("PLUGIN_DISCOVERY_BACKEND_CAMERA", "fake_a");
  {
    CameraManager m({}, box.plugin_paths());
    CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
    CHECK(m.default_backend() == "fake_a");
  }
}

void manual_plugin_names_and_resolve_backend()
{
  Sandbox box;
  box.configure("fake_b, fake_a");
  {
    // An exact plugin name in the manual list loads its backend; the canonical name is the
    // backend name, and create_camera() accepts either.
    CameraManager m({"camera/FakeA"}, box.plugin_paths());
    CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a"}));
    CHECK(m.default_backend() == "fake_a");
    CHECK(m.resolve_backend("") == "fake_a");
    CHECK(m.resolve_backend("fake_a") == "fake_a");
    CHECK(m.resolve_backend("camera/FakeA") == "fake_a");
    CHECK(m.resolve_backend("fake_b").empty());  // not loaded (manual list)
    CHECK(m.resolve_backend("camera/FakeB").empty());
    CHECK(m.resolve_backend("FAKE_A").empty());  // exact, case-sensitive
    CHECK(m.resolve_backend("camera/fakea").empty());
    CHECK(m.resolve_backend("nope").empty());
    const int a0 = m.create_camera(0, "camera/FakeA");
    CHECK(a0 >= 0);
    CHECK(m.camera_backend(a0) == "fake_a");
    CHECK(m.create_camera(1, "FAKE_A") == -1);  // the same exact lookup rejects other cases
  }
  {
    // Configured backends: default, backend name and plugin name resolve; missing is empty.
    CameraManager m({}, box.plugin_paths());
    CHECK(m.resolve_backend("") == "fake_b");
    CHECK(m.resolve_backend("camera/FakeB") == "fake_b");
    CHECK(m.resolve_backend("fake_a") == "fake_a");
    CHECK(m.resolve_backend("camera/FakeA") == "fake_a");
    CHECK(m.resolve_backend("fake_any").empty());  // installed, not configured
    CHECK(m.resolve_backend("Fake_B").empty());
  }
  {
    // A plugin name that differs in case is no plugin name: passed on as a backend name.
    CameraManager m({"camera/fakeb"}, box.plugin_paths());
    CHECK(m.loaded_backends().empty());
    CHECK(m.resolve_backend("").empty());
    CHECK(m.resolve_backend("camera/fakeb").empty());
    CHECK(m.create_camera(5, "camera/fakeb") == -1);
  }
  for (const auto & names :
      {std::vector<std::string>{"FAKE_A"}, std::vector<std::string>{"fake_b", "FAKE_A"}}) {
    // A wrong-case request must fail before even the correctly spelled backend is loaded.
    fake_events::take();
    CameraManager m(names, box.plugin_paths());
    CHECK(m.loaded_backends().empty());
    CHECK(m.resolve_backend("").empty());
    CHECK(m.resolve_backend("FAKE_A").empty());
    CHECK(m.create_camera(0, "fake_a") == -1);
    const auto events = fake_events::take();
    CHECK(!contains(events, "fake_a backend ctor"));
    CHECK(!contains(events, "fake_b backend ctor"));
  }
  {
    // A missing manual default: nothing resolves.
    CameraManager m({"fake_missing"}, box.plugin_paths());
    CHECK(m.resolve_backend("").empty());
    CHECK(m.resolve_backend("fake_missing").empty());
  }
}

void no_configuration_loads_all()
{
  Sandbox box;  // empty config directory
  CameraManager m({}, box.plugin_paths());
  // All compatible backends, by plugin name: camera/FakeA, camera/FakeAny, camera/FakeB.
  CHECK((m.loaded_backends() == std::vector<std::string>{"fake_a", "fake_any", "fake_b"}));
  CHECK(m.default_backend() == "fake_a");
}

void unlisted_ids()
{
  Sandbox box;
  box.configure("fake_any");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.create_camera(42) >= 0);  // not reported, but the backend declares unlisted_ids
}

void empty_device_list()
{
  Sandbox box;
  box.configure("fake_a");
  set_env("FAKE_CAMERA_FAKE_A_DEVICES", "");
  CameraManager m({}, box.plugin_paths());
  CHECK(m.create_camera(0) == -1);
}

void open_failures()
{
  for (const char * mode : {"null", "throw"}) {
    clear_env();
    Sandbox box;
    box.configure("fake_a");
    set_env("FAKE_CAMERA_FAKE_A_OPEN", mode);
    CameraManager m({}, box.plugin_paths());
    CHECK(m.create_camera(0) == -1);
  }
}

void lifecycle_and_frames()
{
  Sandbox box;
  box.configure("fake_a");
  std::vector<std::unique_ptr<qrb_camera::CameraFrame>> frames;
  {
    CameraManager m({}, box.plugin_paths());
    const int i = m.create_camera(1);
    CHECK(i >= 0);
    CHECK(!m.start_camera(i));  // no parameters yet
    auto cfg = one_stream(640, 480);
    CHECK(m.set_camera_parameter(i, cfg));
    CHECK(m.register_callback(i,
        [&frames](std::unique_ptr<qrb_camera::CameraFrame> f) { frames.push_back(std::move(f)); }));
    CHECK(m.start_camera(i));
    CHECK(!m.start_camera(i));  // already started
    CHECK(m.device_now_ns(i) == 1000001);

    CHECK(frames.size() == 1);
    if (!frames.empty()) {
      const auto & f = *frames[0];
      CHECK(f.stream_name == "stream1");
      CHECK(f.width == 640 && f.height == 480);
      CHECK(f.format == "nv12");
      CHECK(f.timestamp == 1000001 - 100);
      CHECK(f.frame_id == 1);
    }

    m.stop_camera(i);
    CHECK(m.destroy_camera(i));
    CHECK(!m.destroy_camera(i));
    CHECK(m.device_now_ns(i) == -1);
    CHECK(m.create_camera(1) >= 0);  // can be created again after destroy
  }
  const auto events = fake_events::take();
  CHECK(contains(events, "fake_a init 1"));
  CHECK(contains(events, "fake_a start 1"));
  CHECK(contains(events, "fake_a stop 1"));
}

void init_and_start_failures()
{
  const std::pair<const char *, const char *> failures[] = {
      {"FAKE_CAMERA_FAKE_A_INIT", "fail"},
      {"FAKE_CAMERA_FAKE_A_START", "fail"},
      {"FAKE_CAMERA_FAKE_A_START", "throw"},  // isolated, reported as a failure
  };
  for (const auto & [knob, mode] : failures) {
    clear_env();
    Sandbox box;
    box.configure("fake_a");
    set_env(knob, mode);
    CameraManager m({}, box.plugin_paths());
    const int i = m.create_camera(0);
    auto cfg = one_stream();
    CHECK(m.set_camera_parameter(i, cfg));
    int frames = 0;
    CHECK(m.register_callback(i, sentinel_callback("cb", &frames)));
    CHECK(!m.start_camera(i));
    const auto events = fake_events::take();
    CHECK(contains(events, "fake_a stop 0"));  // a partial start is released
    CHECK(!contains(events, "cb dtor"));       // the callback stays registered...
    ::unsetenv(knob);
    CHECK(m.start_camera(i));  // ...so a retry delivers to it
    CHECK(frames == 1);
  }
}

// Generic shape checks only: rejected, not truncated, and the previous parameters stay.
void malformed_configs_rejected()
{
  using Config = qrb_camera::CameraConfigure;
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  const int i = m.create_camera(0);
  CHECK(i >= 0);

  auto sourced = two_streams();
  sourced.stream_sources = {"color", "depth"};  // optional: all or nothing
  CHECK(m.set_camera_parameter(i, sourced));
  auto good = one_stream(640, 480);
  CHECK(m.set_camera_parameter(i, good));

  const std::pair<const char *, std::function<void(Config &)>> cases[] = {
      {"negative stream_size", [](Config & c) { c.stream_size = -1; }},
      {"stream_size above the vectors", [](Config & c) { c.stream_size = 2; }},
      {"stream_size below the vectors", [](Config & c) { c.stream_size = 0; }},
      {"extra name", [](Config & c) { c.stream_names.push_back("stream2"); }},
      {"missing format", [](Config & c) { c.stream_formats.clear(); }},
      {"extra width", [](Config & c) { c.stream_widths.push_back(640); }},
      {"missing height", [](Config & c) { c.stream_heights.clear(); }},
      {"extra fps", [](Config & c) { c.stream_fps.push_back(30); }},
      {"missing type", [](Config & c) { c.stream_type.clear(); }},
      {"partial sources",
          [](Config & c) {
            c = two_streams();
            c.stream_sources = {"color"};
          }},
      {"extra sources", [](Config & c) { c.stream_sources = {"color", "depth"}; }},
      {"invalid type",
          [](Config & c) { c.stream_type[0] = static_cast<qrb_camera::StreamType>(7); }},
      {"zero width", [](Config & c) { c.stream_widths[0] = 0; }},
      {"zero height", [](Config & c) { c.stream_heights[0] = 0; }},
      {"zero fps", [](Config & c) { c.stream_fps[0] = 0; }},
      {"empty name", [](Config & c) { c.stream_names[0].clear(); }},
      {"duplicate name",
          [](Config & c) {
            c = two_streams();
            c.stream_names[1] = "stream1";
          }},
  };
  for (const auto & [name, mutate] : cases) {
    Config c = one_stream(1920, 1080);
    mutate(c);
    check(!m.set_camera_parameter(i, c), name, __LINE__);
  }

  std::vector<std::unique_ptr<qrb_camera::CameraFrame>> frames;
  CHECK(m.register_callback(i,
      [&frames](std::unique_ptr<qrb_camera::CameraFrame> f) { frames.push_back(std::move(f)); }));
  fake_events::take();
  CHECK(m.start_camera(i));
  CHECK(frames.size() == 1 && frames[0]->width == 640 && frames[0]->height == 480);
  const auto events = fake_events::take();
  CHECK(contains(events, "fake_a stream stream1 source="));
  CHECK(!contains(events, "fake_a stream stream2 source=depth"));

  // No mutation of a started camera.
  CHECK(!m.set_camera_parameter(i, good));
  CHECK(!m.register_callback(i, [](std::unique_ptr<qrb_camera::CameraFrame>) {}));
  qrb_camera::CameraDataCallbacks late;
  late.error = [] {};
  CHECK(!m.register_data_callbacks(i, late));
  m.stop_camera(i);

  // Zero video streams is the backend's call (e.g. motion/pose only), not the manager's.
  Config motion_only;
  motion_only.realsense.enable_gyro = true;
  CHECK(m.set_camera_parameter(i, motion_only));
  int motion = 0;
  qrb_camera::CameraDataCallbacks callbacks;
  callbacks.motion = [&motion](const qrb_camera::CameraMotion &) { ++motion; };
  CHECK(m.register_data_callbacks(i, callbacks));
  CHECK(m.start_camera(i));
  CHECK(motion == 1);
  CHECK(!contains(fake_events::take(), "fake_a stream stream1 source="));
}

// An asynchronous error clears working(), but the camera stays started for the manager
// until an explicit stop succeeds: no reconfiguration, registration or second start.
void error_keeps_camera_started_until_stop()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  const int i = m.create_camera(0);
  auto cfg = one_stream();
  CHECK(m.set_camera_parameter(i, cfg));
  int errors = 0;
  qrb_camera::CameraDataCallbacks on_error;
  on_error.error = [&errors] { ++errors; };
  CHECK(m.register_data_callbacks(i, on_error));
  CHECK(m.register_callback(i, sentinel_callback("cb")));
  set_env("FAKE_CAMERA_FAKE_A_ERROR", "on");
  CHECK(m.start_camera(i));
  CHECK(errors == 1);  // the device is no longer working()...

  auto rejected = [&] {  // ...but the manager still treats the camera as started
    auto again = one_stream(640, 480);
    qrb_camera::CameraDataCallbacks late;
    late.error = [] {};
    return !m.set_camera_parameter(i, again) &&
           !m.register_callback(i, [](std::unique_ptr<qrb_camera::CameraFrame>) {}) &&
           !m.register_data_callbacks(i, late) && !m.start_camera(i);
  };
  ::unsetenv("FAKE_CAMERA_FAKE_A_ERROR");
  fake_events::take();
  CHECK(rejected());
  CHECK(!contains(fake_events::take(), "fake_a start 0"));  // no second start reached it

  set_env("FAKE_CAMERA_FAKE_A_STOP", "fail");
  m.stop_camera(i);  // a failed stop keeps the guard (and the callbacks)
  CHECK(!contains(fake_events::take(), "cb dtor"));
  CHECK(rejected());
  ::unsetenv("FAKE_CAMERA_FAKE_A_STOP");

  m.stop_camera(i);  // the explicit stop completes the teardown
  CHECK(contains(fake_events::take(), "cb dtor"));
  CHECK(m.set_camera_parameter(i, cfg));
  CHECK(m.register_data_callbacks(i, on_error));
  CHECK(m.start_camera(i));
  m.stop_camera(i);

  // A failed start whose cleanup stop also fails stays started until stop_camera().
  set_env("FAKE_CAMERA_FAKE_A_START", "fail");
  set_env("FAKE_CAMERA_FAKE_A_STOP", "fail");
  CHECK(!m.start_camera(i));
  ::unsetenv("FAKE_CAMERA_FAKE_A_START");
  ::unsetenv("FAKE_CAMERA_FAKE_A_STOP");
  CHECK(!m.start_camera(i));
  CHECK(!m.set_camera_parameter(i, cfg));
  m.stop_camera(i);
  CHECK(m.start_camera(i));
}

// A device that failed to stop may still be delivering: its callbacks must survive.
void stop_failure_retains_callbacks()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  const int i = m.create_camera(0);
  auto cfg = one_stream();
  CHECK(m.set_camera_parameter(i, cfg));
  CHECK(m.register_callback(i, sentinel_callback("cb")));
  CHECK(m.start_camera(i));
  fake_events::take();
  for (const char * mode : {"fail", "throw"}) {
    set_env("FAKE_CAMERA_FAKE_A_STOP", mode);
    m.stop_camera(i);
    const auto e = fake_events::take();
    CHECK(contains(e, std::string("fake_a stop 0 ") + mode));
    CHECK(!contains(e, "fake_a remove_listener"));
    CHECK(!contains(e, "cb dtor"));
  }
  ::unsetenv("FAKE_CAMERA_FAKE_A_STOP");
  m.stop_camera(i);  // a later successful stop removes them
  const auto e = fake_events::take();
  CHECK(index_of(e, "fake_a stop 0") < index_of(e, "fake_a remove_listener"));
  CHECK(index_of(e, "fake_a remove_listener") < index_of(e, "cb dtor"));
  CHECK(contains(e, "cb dtor"));
  CHECK(m.destroy_camera(i));
}

// destroy_camera() / ~CameraManager after a failed stop: device first, then the callbacks.
void destroy_after_stop_failure()
{
  for (const char * mode : {"fail", "throw"}) {
    clear_env();
    Sandbox box;
    box.configure("fake_a");
    {
      CameraManager m({}, box.plugin_paths());
      const int a = m.create_camera(0);
      const int b = m.create_camera(1);
      for (int i : {a, b}) {
        auto cfg = one_stream();
        CHECK(m.set_camera_parameter(i, cfg));
        CHECK(m.register_callback(i, sentinel_callback("cb" + std::to_string(i))));
        CHECK(m.start_camera(i));
      }
      fake_events::take();
      set_env("FAKE_CAMERA_FAKE_A_STOP", mode);
      CHECK(m.destroy_camera(a));
      const auto e = fake_events::take();
      CHECK(contains(e, std::string("fake_a stop 0 ") + mode));
      CHECK(index_of(e, "fake_a device dtor 0") < index_of(e, "cb0 dtor"));
      CHECK(contains(e, "cb0 dtor"));
      CHECK(m.device_now_ns(a) == -1);
    }  // camera b goes with the manager, its stop failing too
    const auto e = fake_events::take();
    CHECK(contains(e, std::string("fake_a stop 1 ") + mode));
    CHECK(index_of(e, "fake_a device dtor 1") < index_of(e, "cb1 dtor"));
    CHECK(index_of(e, "cb1 dtor") < index_of(e, "fake_a backend dtor"));
    CHECK(contains(e, "fake_a backend dtor"));
  }
}

// A listener whose removal fails is kept (the device may hold it) until the device goes.
void remove_listener_failure_isolated()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  const int i = m.create_camera(0);
  auto cfg = one_stream();
  CHECK(m.set_camera_parameter(i, cfg));
  int frames1 = 0, frames2 = 0;
  CHECK(m.register_callback(i, sentinel_callback("cb1", &frames1)));
  CHECK(m.register_callback(i, sentinel_callback("cb2", &frames2)));
  CHECK(m.start_camera(i));
  fake_events::take();

  set_env("FAKE_CAMERA_FAKE_A_REMOVE", "throw");
  m.stop_camera(i);
  auto e = fake_events::take();
  CHECK(contains(e, "fake_a stop 0"));
  CHECK(count(e, "fake_a remove_listener throw") == 2);  // one failure does not skip the next
  CHECK(!contains(e, "cb1 dtor") && !contains(e, "cb2 dtor"));

  CHECK(m.start_camera(i));  // the device is stopped; the kept callbacks still receive
  CHECK(frames1 == 2 && frames2 == 2);
  fake_events::take();
  CHECK(m.destroy_camera(i));
  e = fake_events::take();
  CHECK(index_of(e, "fake_a device dtor 0") < index_of(e, "cb1 dtor"));
  CHECK(index_of(e, "fake_a device dtor 0") < index_of(e, "cb2 dtor"));
  CHECK(contains(e, "cb1 dtor") && contains(e, "cb2 dtor"));
}

void devices_destroyed_before_backends()
{
  Sandbox box;
  box.configure("fake_a, fake_b");
  {
    CameraManager m({}, box.plugin_paths());
    const int a = m.create_camera(0);
    const int b = m.create_camera(5, "fake_b");
    auto cfg = one_stream();
    m.set_camera_parameter(a, cfg);
    m.register_callback(a, [](std::unique_ptr<qrb_camera::CameraFrame>) {});
    CHECK(m.start_camera(a));
    CHECK(b >= 0);
    fake_events::take();
  }  // the manager goes with two open cameras, one of them started
  const auto e = fake_events::take();
  CHECK(index_of(e, "fake_a stop 0") < index_of(e, "fake_a device dtor 0"));
  CHECK(index_of(e, "fake_a device dtor 0") < index_of(e, "fake_a backend dtor"));
  CHECK(index_of(e, "fake_b device dtor 5") < index_of(e, "fake_b backend dtor"));
  CHECK(contains(e, "fake_a backend dtor") && contains(e, "fake_b backend dtor"));
}

void invalid_indices()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, box.plugin_paths());
  auto cfg = one_stream();
  for (int i : {-1, 0, 3}) {
    CHECK(!m.set_camera_parameter(i, cfg));
    CHECK(!m.register_callback(i, [](std::unique_ptr<qrb_camera::CameraFrame>) {}));
    qrb_camera::CameraDataCallbacks callbacks;
    callbacks.error = [] {};
    CHECK(!m.register_data_callbacks(i, callbacks));
    CHECK(!m.start_camera(i));
    m.stop_camera(i);
    CHECK(!m.destroy_camera(i));
    CHECK(m.camera_backend(i).empty());
    CHECK(m.device_now_ns(i) == -1);
  }
}

// colcon's default isolated install: one prefix per package, nothing on PLUGIN_DISCOVERY_PATH,
// AMENT_PREFIX_PATH or CMAKE_PREFIX_PATH; only COLCON_PREFIX_PATH points at the install base.
// (Seen on IQ10: the backend was reported "configured but not installed".)
void colcon_isolated_install()
{
  Sandbox box;
  box.configure("fake_b, fake_a");
  const fs::path base = box.root() / "install";
  Sandbox::write_manifests(base / "fake_pkg_a" / "share" / "camera" / "plugins", &kPlugins[0], 1);
  Sandbox::write_manifests(base / "fake_pkg_b" / "share" / "camera" / "plugins", &kPlugins[1], 1);
  fs::create_directories(base / "unrelated_pkg" / "share");  // no plugins: ignored

  ::unsetenv("AMENT_PREFIX_PATH");
  ::unsetenv("CMAKE_PREFIX_PATH");
  ::setenv("COLCON_PREFIX_PATH", base.c_str(), 1);
  {
    CameraManager m;  // no plugin_paths: the manager searches
    CHECK((m.loaded_backends() == std::vector<std::string>{"fake_b", "fake_a"}));
    CHECK(m.create_camera(5) >= 0);
  }
  // A merged install: <base>/share/camera/plugins.
  const fs::path merged = box.root() / "merged";
  Sandbox::write_manifests(merged / "share" / "camera" / "plugins", &kPlugins[0], 2);
  ::setenv("COLCON_PREFIX_PATH", merged.c_str(), 1);
  {
    CameraManager m;
    CHECK((m.loaded_backends() == std::vector<std::string>{"fake_b", "fake_a"}));
  }
  ::unsetenv("COLCON_PREFIX_PATH");
}

void nothing_installed()
{
  Sandbox box;
  box.configure("fake_a");
  CameraManager m({}, {(fs::temp_directory_path() / "qrb_camera_test_no_such_dir").string()});
  CHECK(m.loaded_backends().empty());
  CHECK(m.list_cameras().empty());
  CHECK(m.create_camera(0) == -1);
}

void run(const char * name, const std::function<void()> & test)
{
  g_case = name;
  clear_env();
  const int before = g_failures;
  test();
  std::cout << (g_failures == before ? "PASS  " : "FAIL  ") << name << std::endl;
}
}  // namespace

int main()
{
  run("default is the first configured backend", default_is_first_configured);
  run("only the configured backends load", config_lists_only_some);
  run("default unsupported: fails, no fallback", default_unsupported_fails);
  run("default fault / probe throws: fails", default_fault_or_throw_fails);
  run("default configured but not installed: fails", default_missing_fails);
  run("default incompatible (ABI): fails", default_incompatible_fails);
  run("old camera interface major: rejected before construction", old_interface_is_rejected);
  run("opaque string ids and shared duplicate checks", opaque_device_ids);
  run("small-data forwarding, exception isolation, error teardown",
      data_callbacks_and_error_teardown);
  run("manual backends replace the configuration", manual_replaces_configuration);
  run("manual plugin names, resolve_backend exact lookup", manual_plugin_names_and_resolve_backend);
  run("no configuration: all compatible backends", no_configuration_loads_all);
  run("unlisted_ids: any camera id", unlisted_ids);
  run("backend reports no camera", empty_device_list);
  run("open returns null / throws", open_failures);
  run("camera lifecycle and frames", lifecycle_and_frames);
  run("init / start failure (or throw) is reported and released", init_and_start_failures);
  run("malformed configurations are rejected, zero streams accepted", malformed_configs_rejected);
  run("device error: started until an explicit stop", error_keeps_camera_started_until_stop);
  run("failed stop keeps the callbacks registered", stop_failure_retains_callbacks);
  run("destroy after a failed stop: device before callbacks", destroy_after_stop_failure);
  run("remove_listener failure is isolated", remove_listener_failure_isolated);
  run("devices are destroyed before their backends", devices_destroyed_before_backends);
  run("invalid indices", invalid_indices);
  run("colcon install: manifests found without PLUGIN_DISCOVERY_PATH", colcon_isolated_install);
  run("nothing installed", nothing_installed);

  std::cout << (g_failures == 0 ? "all passed" : "FAILED") << " (" << g_checks - g_failures << "/"
            << g_checks << " checks)" << std::endl;
  return g_failures == 0 ? 0 : 1;
}
