/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "qrb_camera/camera_manager.hpp"

#include <algorithm>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "frame_listener.hpp"

#ifndef QRB_CAMERA_PLUGIN_DIR
#error "QRB_CAMERA_PLUGIN_DIR must be defined by the build (plugin_discovery_plugin_dir)"
#endif

namespace qrb_camera
{
namespace
{
namespace fs = std::filesystem;

void log(const char * level, const std::string & msg)
{
  std::cout << "[" << level << "] [CameraManager]: " << msg << std::endl;
}

std::string join(const std::vector<std::string> & items)
{
  std::string out;
  for (const auto & item : items) {
    out += (out.empty() ? "" : ", ") + item;
  }
  return out;
}

std::vector<std::string> split_paths(const char * value)
{
  std::vector<std::string> out;
  if (value == nullptr) {
    return out;
  }
  std::stringstream ss(value);
  std::string item;
  while (std::getline(ss, item, ':')) {
    if (!item.empty()) {
      out.push_back(item);
    }
  }
  return out;
}

// See the constructor documentation in camera_manager.hpp.
std::vector<std::string> resolve_plugin_paths(std::vector<std::string> explicit_paths)
{
  if (!explicit_paths.empty()) {
    return explicit_paths;
  }
  const char * env = std::getenv("PLUGIN_DISCOVERY_PATH");
  if (env != nullptr && *env != '\0') {
    return {};  // PluginRegistry reads $PLUGIN_DISCOVERY_PATH itself
  }

  const fs::path rel = fs::path("share") / "camera" / "plugins";
  std::vector<std::string> candidates{QRB_CAMERA_PLUGIN_DIR};
  for (const char * var : {"AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH"}) {
    for (const auto & prefix : split_paths(std::getenv(var))) {
      candidates.push_back((fs::path(prefix) / rel).string());
    }
  }
  // colcon workspaces: $COLCON_PREFIX_PATH holds the install bases. A merged install has
  // <base>/share/camera/plugins; the default isolated install has one prefix per package,
  // <base>/<package>/share/camera/plugins, and colcon does not put a plain CMake package
  // without a CMake config file (like a backend) on any other path variable.
  for (const auto & base : split_paths(std::getenv("COLCON_PREFIX_PATH"))) {
    candidates.push_back((fs::path(base) / rel).string());
    std::error_code ec;
    std::vector<std::string> packages;
    for (fs::directory_iterator it(base, ec), end; !ec && it != end; it.increment(ec)) {
      packages.push_back((it->path() / rel).string());
    }
    std::sort(packages.begin(), packages.end());
    candidates.insert(candidates.end(), packages.begin(), packages.end());
  }

  std::vector<std::string> out;
  std::vector<fs::path> seen;
  for (const auto & dir : candidates) {
    std::error_code ec;
    if (!fs::is_directory(dir, ec)) {
      continue;
    }
    const fs::path key = fs::weakly_canonical(dir, ec);
    if (std::find(seen.begin(), seen.end(), key) != seen.end()) {
      continue;
    }
    seen.push_back(key);
    out.push_back(dir);
  }
  if (out.empty()) {
    out.push_back(QRB_CAMERA_PLUGIN_DIR);  // nothing installed: report against the default
  }
  return out;
}

std::string backend_name(const plugin_discovery::PluginInfo & info)
{
  return info.backend.empty() ? info.name : info.backend;
}

bool has_capability(const plugin_discovery::PluginInfo & info, const char * cap)
{
  return std::find(info.capabilities.begin(), info.capabilities.end(), cap) !=
         info.capabilities.end();
}

// Backend-independent shape checks; a malformed configuration is rejected, never truncated.
// Zero video streams is valid here: a backend may run motion/pose-only, and whether a
// particular zero-stream configuration makes sense is for that backend's init() to decide.
// Stream counts, formats and sources are not checked here either: those limits belong to
// the backend.
bool validate_config(const CameraConfigure & in, std::string & error)
{
  if (in.stream_size < 0) {
    error = "stream_size " + std::to_string(in.stream_size) + " is negative";
    return false;
  }
  const auto size = static_cast<size_t>(in.stream_size);
  const std::pair<const char *, size_t> lengths[] = {
      {"stream names", in.stream_names.size()},
      {"stream formats", in.stream_formats.size()},
      {"stream widths", in.stream_widths.size()},
      {"stream heights", in.stream_heights.size()},
      {"stream fps", in.stream_fps.size()},
      {"stream types", in.stream_type.size()},
  };
  for (const auto & [what, length] : lengths) {
    if (length != size) {
      error = std::to_string(length) + " " + what + " for stream_size " + std::to_string(size);
      return false;
    }
  }
  // Sources are optional, but all or nothing.
  if (!in.stream_sources.empty() && in.stream_sources.size() != size) {
    error = std::to_string(in.stream_sources.size()) + " stream sources for stream_size " +
            std::to_string(size) + " (give one per stream or none)";
    return false;
  }
  std::set<std::string> names;
  for (size_t i = 0; i < size; ++i) {
    const std::string which = "stream " + std::to_string(i);
    if (in.stream_names[i].empty()) {
      error = which + " has an empty name";
      return false;
    }
    if (!names.insert(in.stream_names[i]).second) {
      error = which + ": duplicate stream name '" + in.stream_names[i] + "'";
      return false;
    }
    if (in.stream_widths[i] == 0 || in.stream_heights[i] == 0 || in.stream_fps[i] == 0) {
      error = which + " ('" + in.stream_names[i] + "'): width, height and fps must be nonzero";
      return false;
    }
    if (in.stream_type[i] != StreamType::Track && in.stream_type[i] != StreamType::Snapshot) {
      error = which + " ('" + in.stream_names[i] + "'): invalid stream type " +
              std::to_string(static_cast<uint32_t>(in.stream_type[i]));
      return false;
    }
  }
  return true;
}

// `in` has passed validate_config().
void convert_param(const CameraConfigure & in, std::vector<CameraParam> & out)
{
  CameraParam camera_param;
  camera_param.serial_number = in.serial_number;
  camera_param.dma_heap = in.dma_heap;
  camera_param.buffer_count = in.buffer_count;
  camera_param.realsense = in.realsense;
  for (size_t i = 0; i < static_cast<size_t>(in.stream_size); ++i) {
    StreamParam stream;
    stream.width = in.stream_widths[i];
    stream.height = in.stream_heights[i];
    stream.frame_rate = in.stream_fps[i];
    stream.format = in.stream_formats[i];
    stream.name = in.stream_names[i];
    if (!in.stream_sources.empty()) {
      stream.source = in.stream_sources[i];
    }
    if (in.stream_type[i] == StreamType::Track) {
      camera_param.track_params.push_back(stream);
    } else {
      camera_param.snapshot_params.push_back(stream);
    }
  }
  out.push_back(camera_param);
}
}  // namespace

struct CameraManager::Slot
{
  std::string backend;
  std::string id;
  std::shared_ptr<CameraConfigure> param;
  // Declared before `device`: if a Slot is ever destroyed member-wise, the device goes
  // first and never sees a dangling listener.
  std::vector<std::unique_ptr<FrameListener>> listeners;
  std::unique_ptr<ICameraDevice> device;
  // Owned by the manager, not the backend: set before a start is attempted, cleared only
  // by a successful stop (or a successful partial-start cleanup). An asynchronous device
  // error may clear working() while delivery workers still run; until the camera has been
  // stopped explicitly, its parameters and listeners must not change and it must not be
  // started again.
  bool active = false;

  bool started() const { return active || (device != nullptr && device->working()); }
};

CameraManager::CameraManager(std::vector<std::string> manual_backends,
    std::vector<std::string> plugin_paths)
  : registry_(resolve_plugin_paths(std::move(plugin_paths)))
{
  try {
    registry_.scan();
    // The loader normalizes backend names. Resolve exact plugin names first, and reject a
    // request that would load a differently spelled backend before any library is opened.
    // Missing names still go through the framework's normal missing/no-fallback reporting.
    for (auto & name : manual_backends) {
      if (const auto * info = registry_.find(name)) {
        name = backend_name(*info);
      } else {
        using traits = plugin_discovery::interface_traits<ICameraBackend>;
        const auto plan = registry_.plan(traits::base_class, traits::domain, {name});
        for (const auto & info : plan.plugins) {
          if (backend_name(info) != name) {
            throw std::runtime_error("camera backend '" + name +
                "' does not exactly match '" + backend_name(info) + "'");
          }
        }
      }
    }
    backends_ = registry_.load<ICameraBackend>(manual_backends);
  } catch (const std::exception & e) {
    log("ERROR", std::string("loading the camera backends failed: ") + e.what());
    backends_ = {};
  }
  for (const auto & b : backends_.backends) {
    const std::string configured = backend_name(b.handle.info());
    const std::string reported = b.handle->name();
    if (reported != configured) {
      log("WARNING", "backend " + b.handle.info().name + " calls itself '" + reported +
                         "' but its manifest says '" + configured + "'; the manifest name is used");
    }
  }
  print_summary();
}

CameraManager::~CameraManager()
{
  std::lock_guard<std::mutex> lock(mtx_);
  for (auto & s : slots_) {
    // One camera's teardown failure must not skip the others (or escape the destructor).
    try {
      destroy_locked(*s);
    } catch (const std::exception & e) {
      try {
        log("ERROR", "destroying camera " + s->id + " failed: " + e.what());
      } catch (...) {
      }
    } catch (...) {
      try {
        log("ERROR", "destroying camera " + s->id + " failed");
      } catch (...) {
      }
    }
  }
  slots_.clear();  // before backends_ (member order), stated for clarity
}

void CameraManager::print_summary() const
{
  std::ostringstream os;
  os << "camera backends (" << (backends_.how.empty() ? "none" : backends_.how) << "): ";
  if (backends_.backends.empty()) {
    os << "none loaded";
  }
  for (size_t i = 0; i < backends_.backends.size(); ++i) {
    const auto & b = backends_.backends[i];
    std::vector<std::string> ids;
    for (const auto & d : b.devices) {
      ids.push_back(d.id);
    }
    os << (i ? "; " : "") << backend_name(b.handle.info()) << " [" << join(ids) << "]";
  }
  const std::string def = default_backend();
  os << "; default: " << (def.empty() ? "none" : def);
  log("INFO", os.str());
}

std::vector<CameraEntry> CameraManager::list_cameras() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<CameraEntry> out;
  for (const auto & b : backends_.backends) {
    for (const auto & d : b.devices) {
      out.push_back({backend_name(b.handle.info()), d.id, d.description});
    }
  }
  return out;
}

std::string CameraManager::default_backend() const
{
  const std::string & first = backends_.first;
  if (first.empty()) {
    return "";
  }
  for (const auto & b : backends_.backends) {
    if (b.handle.info().name == first) {
      return backend_name(b.handle.info());
    }
  }
  if (const auto * info = registry_.find(first)) {
    return backend_name(*info);
  }
  return first;  // configured but not installed: `first` is the backend name
}

std::vector<std::string> CameraManager::loaded_backends() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<std::string> out;
  for (const auto & b : backends_.backends) {
    out.push_back(backend_name(b.handle.info()));
  }
  return out;
}

const CameraManager::Loaded * CameraManager::find_loaded(const std::string & backend,
    std::string & error) const
{
  // A skipped entry is named by its plugin name (or by the backend name when missing).
  auto why_skipped = [this](const std::string & wanted, bool by_plugin_name) {
    for (const auto & s : backends_.skipped) {
      const auto * info = registry_.find(s.name);
      const bool match =
          by_plugin_name ? s.name == wanted :
                           (s.name == wanted || (info != nullptr && backend_name(*info) == wanted));
      if (match) {
        return std::string(plugin_discovery::to_string(s.kind)) + ": " + s.reason;
      }
    }
    return std::string();
  };

  std::vector<std::string> loaded;
  for (const auto & b : backends_.backends) {
    loaded.push_back(backend_name(b.handle.info()));
  }
  const std::string loaded_text = loaded.empty() ? "none" : join(loaded);

  if (backend.empty()) {
    const std::string & first = backends_.first;
    if (first.empty()) {
      error = "no camera backend is configured or installed (loaded: none)";
      return nullptr;
    }
    for (const auto & b : backends_.backends) {
      if (b.handle.info().name == first) {
        return &b;
      }
    }
    std::string reason = why_skipped(first, true);
    error = "the default camera backend '" + default_backend() + "' is not available (" +
            (reason.empty() ? "not loaded" : reason) + "); loaded: " + loaded_text +
            ". Name a backend explicitly to use another one";
    return nullptr;
  }

  for (const auto & b : backends_.backends) {
    if (backend_name(b.handle.info()) == backend || b.handle.info().name == backend) {
      return &b;
    }
  }
  std::string reason = why_skipped(backend, false);
  error = "camera backend '" + backend + "' is not available (" +
          (reason.empty() ? "not loaded" : reason) + "); loaded: " + loaded_text;
  return nullptr;
}

std::string CameraManager::resolve_backend(const std::string & backend) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::string error;
  const Loaded * loaded = find_loaded(backend, error);
  return loaded == nullptr ? std::string() : backend_name(loaded->handle.info());
}

CameraManager::Slot * CameraManager::slot(int index, const char * what)
{
  return const_cast<Slot *>(static_cast<const CameraManager *>(this)->slot(index, what));
}

const CameraManager::Slot * CameraManager::slot(int index, const char * what) const
{
  if (index < 0 || static_cast<size_t>(index) >= slots_.size() ||
      slots_[index]->device == nullptr) {
    log("WARNING", std::string(what) + ": no camera with index " + std::to_string(index) +
                       "; create the camera first");
    return nullptr;
  }
  return slots_[index].get();
}

int CameraManager::create_camera(uint32_t camera_id, const std::string & backend)
{
  return create_camera(std::to_string(camera_id), backend);
}

int CameraManager::create_camera(const std::string & id, const std::string & backend)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (id.empty()) {
    log("ERROR", "create_camera: empty device id");
    return -1;
  }

  std::string error;
  const Loaded * loaded = find_loaded(backend, error);
  if (loaded == nullptr) {
    log("ERROR", "create_camera(" + id + "): " + error);
    return -1;
  }
  const auto & info = loaded->handle.info();
  const std::string name = backend_name(info);

  plugin_discovery::DeviceInfo device_info{id, "", ""};
  bool reported = false;
  std::vector<std::string> ids;
  for (const auto & d : loaded->devices) {
    ids.push_back(d.id);
    if (d.id == id) {
      device_info = d;
      reported = true;
    }
  }
  if (!reported && !has_capability(info, kCapabilityUnlistedIds)) {
    log("ERROR", "create_camera(" + id + "): backend '" + name + "' does not report camera " + id +
                     " (it reports: " + (ids.empty() ? "none" : join(ids)) + ")");
    return -1;
  }

  for (const auto & s : slots_) {
    if (s->device != nullptr && s->backend == name && s->id == id) {
      log("ERROR", "create_camera(" + id + "): camera " + id + " of backend '" + name +
                       "' already exists; destroy it first");
      return -1;
    }
  }

  std::unique_ptr<ICameraDevice> device;
  try {
    device = loaded->handle->open(device_info);
  } catch (const std::exception & e) {
    log("ERROR",
        "create_camera(" + id + "): backend '" + name + "' failed to open it: " + e.what());
    return -1;
  }
  if (device == nullptr) {
    log("ERROR", "create_camera(" + id + "): backend '" + name + "' failed to open it");
    return -1;
  }

  auto s = std::make_unique<Slot>();
  s->backend = name;
  s->id = id;
  s->device = std::move(device);
  slots_.push_back(std::move(s));
  log("INFO", "created camera " + id + " on backend '" + name + "'");
  return static_cast<int>(slots_.size() - 1);
}

bool CameraManager::set_camera_parameter(int index, CameraConfigure & param)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "set_camera_parameter");
  if (s == nullptr) {
    return false;
  }
  if (s->started()) {
    log("WARNING", "set_camera_parameter: camera " + s->id + " is started; stop it first");
    return false;
  }
  std::string error;
  if (!validate_config(param, error)) {
    // The previous parameters, if any, stay in effect.
    log("ERROR", "set_camera_parameter: invalid configuration for camera " + s->id + ": " +
                     error);
    return false;
  }
  s->param = std::make_shared<CameraConfigure>(param);
  return true;
}

bool CameraManager::register_callback(int index, ImageCallback image_cb)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "register_callback");
  if (s == nullptr) {
    return false;
  }
  if (s->started()) {
    log("WARNING", "register_callback: camera " + s->id + " is started; register before start");
    return false;
  }
  if (!image_cb) {
    log("WARNING", "register_callback: empty callback");
    return false;
  }
  auto listener = std::make_unique<FrameListener>(std::move(image_cb));
  s->device->add_listener(listener.get());
  s->listeners.push_back(std::move(listener));
  return true;
}

bool CameraManager::register_data_callbacks(int index, CameraDataCallbacks callbacks)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "register_data_callbacks");
  if (s == nullptr) {
    return false;
  }
  if (s->started()) {
    log("WARNING",
        "register_data_callbacks: camera " + s->id + " is started; register before start");
    return false;
  }
  if (!callbacks.motion && !callbacks.pose && !callbacks.metadata && !callbacks.device_info &&
      !callbacks.pointcloud && !callbacks.error) {
    log("WARNING", "register_data_callbacks: empty callbacks");
    return false;
  }
  auto listener = std::make_unique<FrameListener>(std::move(callbacks));
  s->device->add_listener(listener.get());
  s->listeners.push_back(std::move(listener));
  return true;
}

bool CameraManager::start_camera(int index)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "start_camera");
  if (s == nullptr) {
    return false;
  }
  if (s->param == nullptr) {
    log("WARNING", "start_camera: set the camera parameters before starting the camera");
    return false;
  }
  if (s->started()) {
    log("WARNING", "start_camera: camera " + s->id +
                       " is already started (or stopped by an error); call stop_camera first");
    return false;
  }

  std::vector<CameraParam> param;
  convert_param(*s->param, param);
  s->active = true;  // before anything can start delivering
  std::string failure;
  try {
    s->device->set_param(param);
    if (!s->device->init()) {
      failure = "init failed";
    } else if (const int ret = s->device->start_camera(); ret != 0) {
      failure = "start failed (" + std::to_string(ret) + ")";
    }
  } catch (const std::exception & e) {
    failure = std::string("threw: ") + e.what();
  } catch (...) {
    failure = "threw an unknown exception";
  }
  if (!failure.empty()) {
    log("ERROR", "start_camera: camera " + s->id + " on backend '" + s->backend + "': " +
                     failure);
    // Release whatever a partial start acquired (stop_camera() is idle-safe). The
    // callbacks stay registered, so start_camera() may be retried once that cleanup
    // succeeded; otherwise stop_camera() is needed first.
    try {
      const int ret = s->device->stop_camera();
      if (ret != 0) {
        log("WARNING", "start_camera: cleanup stop of camera " + s->id + " returned " +
                           std::to_string(ret) + "; call stop_camera before retrying");
      } else {
        s->active = false;
      }
    } catch (const std::exception & e) {
      log("WARNING", "start_camera: cleanup stop of camera " + s->id + " threw: " + e.what());
    } catch (...) {
      log("WARNING", "start_camera: cleanup stop of camera " + s->id + " threw");
    }
    return false;
  }
  log("INFO", "started camera " + s->id + " on backend '" + s->backend + "'");
  return true;
}

bool CameraManager::stop_locked(Slot & s)
{
  if (s.device == nullptr) {
    return true;
  }
  // An error may clear working() before the backend has joined its delivery workers.
  // stop_camera() is also an idle-safe teardown operation; do not skip it on that flag.
  const std::string what = "stop_camera: camera " + s.id + " on backend '" + s.backend + "'";
  std::string failure;
  try {
    const int ret = s.device->stop_camera();
    if (ret != 0) {
      failure = "returned " + std::to_string(ret);
    }
  } catch (const std::exception & e) {
    failure = std::string("threw: ") + e.what();
  } catch (...) {
    failure = "threw an unknown exception";
  }
  if (!failure.empty()) {
    // The device may still be delivering: its listeners must stay alive and registered
    // (until a later successful stop, or until the device itself is destroyed).
    log("ERROR", what + " " + failure + "; the callbacks stay registered");
    return false;  // still active
  }
  s.active = false;
  // After stopping, so no frame is being delivered to a listener that is going away.
  // A listener whose removal fails is kept: the device may still hold its pointer.
  std::vector<std::unique_ptr<FrameListener>> kept;
  for (auto & listener : s.listeners) {
    try {
      s.device->remove_listener(listener.get());
      continue;
    } catch (const std::exception & e) {
      log("ERROR", what + ": remove_listener threw: " + e.what() + "; the callback is kept");
    } catch (...) {
      log("ERROR", what + ": remove_listener threw; the callback is kept");
    }
    kept.push_back(std::move(listener));
  }
  s.listeners = std::move(kept);
  return s.listeners.empty();
}

void CameraManager::stop_camera(int index)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "stop_camera");
  if (s != nullptr) {
    stop_locked(*s);
  }
}

void CameraManager::destroy_locked(Slot & s)
{
  stop_locked(s);  // failures are logged; the device is destroyed regardless
  // The device first (its destructor stops and joins its workers per the interface
  // contract), while the backend that created it is still loaded; only then the
  // listeners a failed stop or remove_listener() left registered with it.
  s.device.reset();
  s.active = false;
  s.listeners.clear();
  s.param.reset();
}

bool CameraManager::destroy_camera(int index)
{
  std::lock_guard<std::mutex> lock(mtx_);
  Slot * s = slot(index, "destroy_camera");
  if (s == nullptr) {
    return false;
  }
  destroy_locked(*s);
  return true;
}

std::string CameraManager::camera_backend(int index) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  const Slot * s = slot(index, "camera_backend");
  return s == nullptr ? "" : s->backend;
}

int64_t CameraManager::device_now_ns(int index) const
{
  std::lock_guard<std::mutex> lock(mtx_);
  const Slot * s = slot(index, "device_now_ns");
  return s == nullptr ? -1 : s->device->now_ns();
}
}  // namespace qrb_camera
