/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "realsense_camera.hpp"

// SDK-free helpers of the stable qrb_camera core. The DMA pool state, its lease control
// blocks and the intrinsics owners are created and destroyed by core code, so frames a
// consumer still holds stay valid after this plugin is unloaded.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

#include "qrb_camera/dma_buffer_pool.hpp"
#include "qrb_camera/frame_ownership.hpp"
#include "qrb_camera/realsense_support.hpp"

namespace qrb_camera
{
namespace
{
using namespace realsense;

int64_t system_now()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch())
      .count();
}
int64_t steady_now()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
void log(const std::string & message)
{
  std::cerr << "[RealSense] " << message << std::endl;
}

// --------------------------------------------------------------- SDK <-> names
bool source_to_sdk(const std::string & source, rs2_stream & stream, int & index)
{
  static const std::map<std::string, std::pair<rs2_stream, int>> table{
      {"color", {RS2_STREAM_COLOR, 0}}, {"depth", {RS2_STREAM_DEPTH, 0}},
      {"infrared1", {RS2_STREAM_INFRARED, 1}}, {"infrared2", {RS2_STREAM_INFRARED, 2}},
      {"fisheye1", {RS2_STREAM_FISHEYE, 1}}, {"fisheye2", {RS2_STREAM_FISHEYE, 2}},
      {"confidence", {RS2_STREAM_CONFIDENCE, 0}}};
  auto found = table.find(source);
  if (found == table.end()) {
    return false;
  }
  stream = found->second.first;
  index = found->second.second;
  return true;
}

std::string source_from_sdk(rs2_stream stream, int index)
{
  switch (stream) {
    case RS2_STREAM_COLOR:
      return index == 0 ? "color" : "";
    case RS2_STREAM_DEPTH:
      return index == 0 ? "depth" : "";
    case RS2_STREAM_INFRARED:
      return index == 1 ? "infrared1" : (index == 2 ? "infrared2" : "");
    case RS2_STREAM_FISHEYE:
      return index == 1 ? "fisheye1" : (index == 2 ? "fisheye2" : "");
    case RS2_STREAM_CONFIDENCE:
      return index == 0 ? "confidence" : "";
    case RS2_STREAM_ACCEL:
      return index == 0 ? "accel" : "";
    case RS2_STREAM_GYRO:
      return index == 0 ? "gyro" : "";
    case RS2_STREAM_POSE:
      return index == 0 ? "pose" : "";
    default:
      return "";
  }
}

// Maps the SDK pixel format to the published encoding for a source. Y8 and RAW8 both
// resolve to mono8 for fisheye/confidence; the actual device format is kept in the
// ProfileDesc and used to enable the stream.
std::string encoding_from_sdk(const std::string & source, rs2_format format)
{
  switch (format) {
    case RS2_FORMAT_RGB8:
      return source == "color" ? "rgb8" : "";
    case RS2_FORMAT_BGR8:
      return source == "color" ? "bgr8" : "";
    case RS2_FORMAT_Z16:
      return source == "depth" ? "16UC1" : "";
    case RS2_FORMAT_Y8:
      return (source == "infrared1" || source == "infrared2" || source == "fisheye1" ||
                 source == "fisheye2") ?
                 "mono8" :
                 "";
    case RS2_FORMAT_RAW8:
      return (source == "fisheye1" || source == "fisheye2" || source == "confidence") ? "mono8" :
                                                                                        "";
    case RS2_FORMAT_Y16:
      return (source == "infrared1" || source == "infrared2") ? "mono16" : "";
    default:
      return "";
  }
}

unsigned int format_bpp(const std::string & format)
{
  if (format == "mono8") {
    return 1;
  }
  if (format == "rgb8" || format == "bgr8") {
    return 3;
  }
  return 2;
}

std::string info_or_empty(const rs2::device & device, rs2_camera_info info)
{
  try {
    if (device.supports(info)) {
      return device.get_info(info);
    }
  } catch (const std::exception &) {
  }
  return {};
}

DeviceDesc describe_device(const rs2::device & device)
{
  DeviceDesc desc;
  desc.name = info_or_empty(device, RS2_CAMERA_INFO_NAME);
  desc.serial_number = info_or_empty(device, RS2_CAMERA_INFO_SERIAL_NUMBER);
  desc.firmware_version = info_or_empty(device, RS2_CAMERA_INFO_FIRMWARE_VERSION);
  desc.product_id = info_or_empty(device, RS2_CAMERA_INFO_PRODUCT_ID);
  desc.usb_type = info_or_empty(device, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);
  desc.physical_port = info_or_empty(device, RS2_CAMERA_INFO_PHYSICAL_PORT);
  return desc;
}

ProfileDesc describe_profile(const std::string & sensor,
    const rs2::stream_profile & profile,
    int sensor_index = -1)
{
  ProfileDesc desc;
  desc.sensor_index = sensor_index;
  desc.sensor = sensor;
  desc.sdk_stream = profile.stream_type();
  desc.sdk_stream_index = profile.stream_index();
  desc.sdk_format_id = profile.format();
  desc.sdk_format = rs2_format_to_string(profile.format());
  desc.fps = static_cast<uint32_t>(std::max(0, profile.fps()));
  desc.is_default = profile.is_default();
  desc.source = source_from_sdk(profile.stream_type(), profile.stream_index());
  if (desc.source.empty()) {
    desc.source = std::string("sdk:") + rs2_stream_to_string(profile.stream_type()) + "/" +
                  std::to_string(profile.stream_index());
  }
  if (auto video = profile.as<rs2::video_stream_profile>()) {
    desc.width = static_cast<uint32_t>(video.width());
    desc.height = static_cast<uint32_t>(video.height());
    desc.encoding = encoding_from_sdk(desc.source, profile.format());
  }
  return desc;
}

// Enumerates every sensor (the first<depth_sensor>() shortcut throws on devices without one).
std::vector<ProfileDesc> discover_profiles(const rs2::device & device)
{
  std::vector<ProfileDesc> result;
  int sensor_index = 0;
  for (auto && sensor : device.query_sensors()) {
    std::string name;
    try {
      if (sensor.supports(RS2_CAMERA_INFO_NAME)) {
        name = sensor.get_info(RS2_CAMERA_INFO_NAME);
      }
    } catch (const std::exception &) {
    }
    for (auto && profile : sensor.get_stream_profiles()) {
      result.push_back(describe_profile(name, profile, sensor_index));
    }
    ++sensor_index;
  }
  return result;
}

// Filled as a plain value here; the shared owner is created by the core (make_intrinsics),
// never by a make_shared<> instantiated in this plugin.
std::shared_ptr<const CameraIntrinsicParam> camera_intrinsics(
    const rs2::video_stream_profile & profile)
{
  auto sdk = profile.get_intrinsics();
  CameraIntrinsicParam value{};
  value.width = sdk.width;
  value.height = sdk.height;
  switch (sdk.model) {
    case RS2_DISTORTION_NONE:
    case RS2_DISTORTION_BROWN_CONRADY:
      value.distortion_model = "plumb_bob";
      break;
    case RS2_DISTORTION_KANNALA_BRANDT4:
      value.distortion_model = "equidistant";
      break;
    // Do not label SDK-specific models as standard ROS Brown-Conrady.
    case RS2_DISTORTION_INVERSE_BROWN_CONRADY:
      value.distortion_model = "realsense_inverse_brown_conrady";
      break;
    case RS2_DISTORTION_MODIFIED_BROWN_CONRADY:
      value.distortion_model = "realsense_modified_brown_conrady";
      break;
    case RS2_DISTORTION_FTHETA:
      value.distortion_model = "realsense_ftheta";
      break;
    default:
      throw std::runtime_error("unknown RealSense distortion model");
  }
  const int count = sdk.model == RS2_DISTORTION_KANNALA_BRANDT4 ? 4 : 5;
  for (int i = 0; i < count; ++i) {
    value.distortion_params.push_back(sdk.model == RS2_DISTORTION_NONE ? 0.0 : sdk.coeffs[i]);
  }
  value.camera_matrix[0] = sdk.fx;
  value.camera_matrix[2] = sdk.ppx;
  value.camera_matrix[4] = sdk.fy;
  value.camera_matrix[5] = sdk.ppy;
  value.camera_matrix[8] = 1.0;
  value.projection_matrix[0] = sdk.fx;
  value.projection_matrix[2] = sdk.ppx;
  value.projection_matrix[5] = sdk.fy;
  value.projection_matrix[6] = sdk.ppy;
  value.projection_matrix[10] = 1.0;
  return make_intrinsics(std::move(value));
}

// --------------------------------------------------------------- threading helpers
template <class T>
class BoundedQueue
{
public:
  enum class Result
  {
    Item,
    Timeout,
    Closed
  };
  explicit BoundedQueue(std::size_t capacity) : capacity_(capacity) {}
  // Never blocks; returns false (and counts a drop) when full or closed.
  bool push(T && value)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) {
        return false;
      }
      if (items_.size() >= capacity_) {
        ++dropped_;
        return false;
      }
      items_.push_back(std::move(value));
    }
    condition_.notify_one();
    return true;
  }
  Result pop(T & out, std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait_for(lock, timeout, [this] { return closed_ || !items_.empty(); });
    if (closed_) {
      return Result::Closed;
    }
    if (items_.empty()) {
      return Result::Timeout;
    }
    out = std::move(items_.front());
    items_.pop_front();
    return Result::Item;
  }
  void close()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      items_.clear();
    }
    condition_.notify_all();
  }
  uint64_t dropped() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<T> items_;
  std::size_t capacity_;
  uint64_t dropped_{0};
  bool closed_{false};
};

// Copy-on-write listener list so workers can snapshot without holding a lock while calling out.
void note_drop(const char * what, uint64_t count);

thread_local bool tls_in_worker = false;

class ListenerHub
{
public:
  void add(ICameraListener * listener)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = std::make_shared<std::vector<ICameraListener *>>(*listeners_);
    next->push_back(listener);
    listeners_ = next;
  }
  void remove(ICameraListener * listener)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = std::make_shared<std::vector<ICameraListener *>>(*listeners_);
    next->erase(std::remove(next->begin(), next->end(), listener), next->end());
    listeners_ = next;
  }
  std::shared_ptr<const std::vector<ICameraListener *>> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return listeners_;
  }
  template <class F>
  void dispatch(F && call) const
  {
    // A throwing listener must not kill the acquisition: log, count and continue.
    for (auto * listener : *snapshot()) {
      try {
        call(listener);
      } catch (const std::exception & error) {
        note_drop(("listener exception (" + std::string(error.what()) + "), count").c_str(),
            ++listener_errors_);
      } catch (...) {
        note_drop("listener unknown exception, count", ++listener_errors_);
      }
    }
  }

private:
  mutable std::atomic<uint64_t> listener_errors_{0};
  mutable std::mutex mutex_;
  std::shared_ptr<const std::vector<ICameraListener *>> listeners_{
      std::make_shared<std::vector<ICameraListener *>>()};
};

// Maps SDK timestamps to wall-clock ns. Hardware clocks are anchored per sensor
// (HardwareClockAnchors); the key comes from the stream's owning sensor.
class TimeBase
{
public:
  void convert(const rs2::frame & frame, int64_t arrival, int clock_key, CameraDataStamp & stamp)
  {
    const double timestamp_ms = frame.get_timestamp();
    if (!std::isfinite(timestamp_ms) || timestamp_ms < 0 || timestamp_ms > 9.0e12) {
      throw std::runtime_error("invalid RealSense timestamp");
    }
    const int64_t raw = static_cast<int64_t>(timestamp_ms * 1000000.0);
    auto domain = frame.get_frame_timestamp_domain();
    int64_t value = raw;
    if (domain == RS2_TIMESTAMP_DOMAIN_HARDWARE_CLOCK) {
      value = anchors_.to_wall(clock_key, raw, arrival);
      stamp.timestamp_domain = "hardware_clock";
    } else if (domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME) {
      stamp.timestamp_domain = "system_time";
    } else if (domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME) {
      stamp.timestamp_domain = "global_time";
    } else {
      throw std::runtime_error("unknown RealSense timestamp domain");
    }
    stamp.timestamp = value;
    stamp.arrival_timestamp = arrival;
    stamp.frame_number = frame.get_frame_number();
  }

private:
  HardwareClockAnchors anchors_;
};

// Enumerates every metadata ID the frame supports (unreadable values are skipped).
CameraMetadata collect_metadata(const std::string & name,
    const rs2::frame & frame,
    const CameraDataStamp & stamp)
{
  CameraMetadata metadata;
  metadata.stamp = stamp;
  metadata.stamp.stream_name = name;
  for (int i = 0; i < static_cast<int>(RS2_FRAME_METADATA_COUNT); ++i) {
    const auto id = static_cast<rs2_frame_metadata_value>(i);
    try {
      if (frame.supports_frame_metadata(id)) {
        metadata.values.emplace_back(
            rs2_frame_metadata_to_string(id), static_cast<int64_t>(frame.get_frame_metadata(id)));
      }
    } catch (const std::exception &) {
    }
  }
  return metadata;
}

struct MotionItem
{
  CameraMotion data;
  CameraMetadata metadata;
  bool has_metadata{false};
};
struct PoseItem
{
  CameraPose data;
  CameraMetadata metadata;
  bool has_metadata{false};
};

void note_drop(const char * what, uint64_t count)
{
  if (count == 1 || count % 100 == 0) {
    log(std::string(what) + " dropped=" + std::to_string(count));
  }
}
}  // namespace

// --------------------------------------------------------------------------- Runtime
namespace
{
struct ImageStream
{
  StreamParam param;
  ProfileDesc profile;
  ImageLayout layout{};
  std::shared_ptr<const CameraIntrinsicParam> intrinsics;
  std::unique_ptr<DmaBufferPool> pool;
  std::atomic<uint64_t> dropped{0};
  // Only touched by the video worker; restarted with every Runtime.
  MemberIdentity last;
  uint64_t repeated{0};
  rs2_stream stream{RS2_STREAM_ANY};
  int index{0};
  unsigned int bpp{0};
};

struct DerivedStream
{
  std::string name;
  std::string coordinate_stream;
  std::string format;
  uint32_t width{0}, height{0};
  ImageLayout layout{};
  std::shared_ptr<const CameraIntrinsicParam> intrinsics;
  std::unique_ptr<DmaBufferPool> pool;
  std::atomic<uint64_t> dropped{0};
  double depth_scale{0.0};
  unsigned int bpp{0};
};

struct VideoItem
{
  rs2::frame frame;  // frameset or a single (non synchronized) video frame
  int64_t arrival{0};
};

// All state shared between the SDK callback, the workers and the camera object. The SDK
// callback owns a shared_ptr, so it can never observe freed state.
struct Runtime
{
  // Written before the workers start; read-only afterwards.
  CameraParam config;
  std::shared_ptr<ListenerHub> hub;
  std::vector<std::unique_ptr<ImageStream>> images;
  std::map<std::pair<int, int>, ImageStream *> by_sdk;
  ImageStream * depth{nullptr};
  ImageStream * color{nullptr};  // stream the point cloud texture / alignment uses
  ImageStream * cloud_color{nullptr};
  std::unique_ptr<DerivedStream> aligned;
  std::unique_ptr<DerivedStream> filtered;
  PointCloudLayout cloud_layout{};
  std::unique_ptr<DmaBufferPool> cloud_pool;
  double depth_scale{0.0};
  std::unique_ptr<rs2::align> align;
  std::unique_ptr<rs2::spatial_filter> spatial;
  std::unique_ptr<rs2::temporal_filter> temporal;
  std::unique_ptr<rs2::hole_filling_filter> hole;
  std::unique_ptr<rs2::pointcloud> cloud;
  std::atomic<bool> * working_flag{nullptr};  // touched by workers only (joined before free)

  // Used by the SDK callback.
  std::atomic<bool> accepting{true};
  std::atomic<bool> failed{false};
  std::atomic<bool> error_reported{false};
  std::atomic<int64_t> last_activity{0};
  TimeBase time_base;
  // (rs2_stream, index) -> owning sensor index; filled before the pipeline starts.
  std::map<std::pair<int, int>, int> clock_keys;
  int clock_key(const rs2::frame & frame) const
  {
    auto profile = frame.get_profile();
    auto found = clock_keys.find({profile.stream_type(), profile.stream_index()});
    return found == clock_keys.end() ? -1 : found->second;
  }
  BoundedQueue<VideoItem> video_queue{3};
  BoundedQueue<MotionItem> accel_queue{2048};
  BoundedQueue<MotionItem> gyro_queue{2048};
  BoundedQueue<PoseItem> pose_queue{1024};
  std::mutex error_mutex;
  std::string error_message;

  std::vector<std::thread> workers;
  uint64_t cloud_counter{0};
  uint64_t cloud_repeated{0};  // worker-only, like cloud_counter
  std::atomic<uint64_t> cloud_dropped{0};
  std::atomic<uint64_t> cloud_incomplete{0};

  void fail(const std::string & message)
  {
    if (failed.exchange(true)) {
      return;
    }
    accepting.store(false, std::memory_order_release);  // stop feeding queues after a failure
    {
      std::lock_guard<std::mutex> lock(error_mutex);
      error_message = message;
    }
    log("acquisition failed: " + message);
  }

  // Runs on every worker iteration: failure reporting and the no-data watchdog.
  void idle_check()
  {
    if (!failed.load() && accepting.load() &&
        steady_now() - last_activity.load() > 5LL * 1000000000LL) {
      fail("no RealSense data for 5 seconds");
    }
    if (failed.load() && !error_reported.exchange(true)) {
      if (working_flag) {
        working_flag->store(false);
      }
      hub->dispatch([](ICameraListener * l) { l->on_error(); });
    }
  }

  void close_queues()
  {
    video_queue.close();
    accel_queue.close();
    gyro_queue.close();
    pose_queue.close();
  }

  // ----------------------------------------------------------- SDK thread
  void push_motion(const rs2::motion_frame & motion, int64_t arrival)
  {
    const auto type = motion.get_profile().stream_type();
    if (type != RS2_STREAM_ACCEL && type != RS2_STREAM_GYRO) {
      return;
    }
    MotionItem item;
    CameraMotion & out = item.data;
    out.source = type == RS2_STREAM_ACCEL ? "accel" : "gyro";
    out.stamp.stream_name = out.source;
    time_base.convert(motion, arrival, clock_key(motion), out.stamp);
    const auto data = motion.get_motion_data();
    out.xyz[0] = data.x;
    out.xyz[1] = data.y;
    out.xyz[2] = data.z;
    // Metadata is read here (the SDK frame is not retained in the bounded queue).
    if (config.realsense.publish_metadata) {
      item.metadata = collect_metadata(out.source, motion, out.stamp);
      item.has_metadata = true;
    }
    auto & queue = type == RS2_STREAM_ACCEL ? accel_queue : gyro_queue;
    if (!queue.push(std::move(item))) {
      note_drop(type == RS2_STREAM_ACCEL ? "accel queue" : "gyro queue", queue.dropped());
    }
  }

  void push_pose(const rs2::pose_frame & frame, int64_t arrival)
  {
    PoseItem item;
    CameraPose & out = item.data;
    out.stamp.stream_name = "pose";
    time_base.convert(frame, arrival, clock_key(frame), out.stamp);
    const auto pose = frame.get_pose_data();
    out.translation[0] = pose.translation.x;
    out.translation[1] = pose.translation.y;
    out.translation[2] = pose.translation.z;
    out.rotation[0] = pose.rotation.x;
    out.rotation[1] = pose.rotation.y;
    out.rotation[2] = pose.rotation.z;
    out.rotation[3] = pose.rotation.w;
    out.velocity[0] = pose.velocity.x;
    out.velocity[1] = pose.velocity.y;
    out.velocity[2] = pose.velocity.z;
    out.angular_velocity[0] = pose.angular_velocity.x;
    out.angular_velocity[1] = pose.angular_velocity.y;
    out.angular_velocity[2] = pose.angular_velocity.z;
    out.acceleration[0] = pose.acceleration.x;
    out.acceleration[1] = pose.acceleration.y;
    out.acceleration[2] = pose.acceleration.z;
    out.angular_acceleration[0] = pose.angular_acceleration.x;
    out.angular_acceleration[1] = pose.angular_acceleration.y;
    out.angular_acceleration[2] = pose.angular_acceleration.z;
    out.tracker_confidence = pose.tracker_confidence;
    out.mapper_confidence = pose.mapper_confidence;
    if (config.realsense.publish_metadata) {
      item.metadata = collect_metadata("pose", frame, out.stamp);
      item.has_metadata = true;
    }
    if (!pose_queue.push(std::move(item))) {
      note_drop("pose queue", pose_queue.dropped());
    }
  }

  // Entry point of the pipeline callback. The pipeline aggregator forwards motion and pose
  // frames individually (they are not in the synchronized set), so every sample arrives
  // here instead of only the last value per video frameset. Never throws, never blocks.
  void on_sdk_frame(const rs2::frame & frame) noexcept
  {
    try {
      if (!accepting.load(std::memory_order_acquire)) {
        return;
      }
      const int64_t arrival = system_now();
      last_activity.store(steady_now());
      if (rs2::frameset set = frame.as<rs2::frameset>()) {
        if (!video_queue.push(VideoItem{frame, arrival})) {
          note_drop("video queue", video_queue.dropped());
        }
      } else if (rs2::motion_frame motion = frame.as<rs2::motion_frame>()) {
        push_motion(motion, arrival);
      } else if (rs2::pose_frame pose = frame.as<rs2::pose_frame>()) {
        push_pose(pose, arrival);
      } else if (rs2::video_frame video = frame.as<rs2::video_frame>()) {
        if (!video_queue.push(VideoItem{frame, arrival})) {
          note_drop("video queue", video_queue.dropped());
        }
      }
    } catch (const std::exception & error) {
      fail(error.what());
    } catch (...) {
      fail("unknown SDK callback error");
    }
  }

  // ----------------------------------------------------------- workers
  template <class T>
  void run_worker(BoundedQueue<T> & queue, void (Runtime::*handler)(T &))
  {
    tls_in_worker = true;  // stop_camera() from a listener callback would self-join
    for (;;) {
      T item;
      auto result = queue.pop(item, std::chrono::milliseconds(100));
      if (result == BoundedQueue<T>::Result::Closed) {
        break;
      }
      if (result == BoundedQueue<T>::Result::Item && !failed.load()) {
        try {
          (this->*handler)(item);
        } catch (const std::exception & error) {
          fail(error.what());
        }
      }
      idle_check();
    }
  }

  void handle_motion(MotionItem & item)
  {
    hub->dispatch([&](ICameraListener * l) { l->on_motion(item.data); });
    if (item.has_metadata) {
      hub->dispatch([&](ICameraListener * l) { l->on_frame_metadata(item.metadata); });
    }
  }
  void handle_pose(PoseItem & item)
  {
    hub->dispatch([&](ICameraListener * l) { l->on_pose(item.data); });
    if (item.has_metadata) {
      hub->dispatch([&](ICameraListener * l) { l->on_frame_metadata(item.metadata); });
    }
  }

  void emit_image(const std::string & name,
      const std::string & coordinate,
      const std::string & format,
      const ImageLayout & layout,
      unsigned int bpp,
      uint32_t width,
      uint32_t height,
      DmaBufferPool & pool,
      std::atomic<uint64_t> & dropped,
      const std::shared_ptr<const CameraIntrinsicParam> & intrinsics,
      double depth_scale,
      const rs2::video_frame & video,
      const CameraDataStamp & stamp)
  {
    if (static_cast<unsigned int>(video.get_bytes_per_pixel()) != bpp ||
        video.get_width() != static_cast<int>(width) ||
        video.get_height() != static_cast<int>(height)) {
      throw std::runtime_error("RealSense frame layout changed unexpectedly for " + name);
    }
    auto buffer = pool.acquire();
    if (!buffer) {
      note_drop(("pool exhausted for " + name + ",").c_str(), ++dropped);
      return;
    }
    buffer->copy_rows(video.get_data(), video.get_data_size(), video.get_stride_in_bytes(),
        static_cast<std::size_t>(width) * bpp, height, layout.stride);
    CameraFrame frame{};
    frame.stream_name = name;
    frame.coordinate_stream = coordinate;
    frame.frame_id = static_cast<uint32_t>(stamp.frame_number);
    frame.width = width;
    frame.height = height;
    frame.stride = layout.stride;
    frame.slice = layout.slice;
    frame.format = format;
    frame.timestamp = stamp.timestamp;
    frame.arrival_timestamp = stamp.arrival_timestamp;
    frame.timestamp_domain = stamp.timestamp_domain;
    frame.fd = buffer->fd;
    frame.data = buffer->data;
    frame.size = buffer->size;
    frame.buffer_owner = buffer;
    frame.intrinsics = intrinsics;
    frame.depth_scale = depth_scale;
    hub->dispatch([&](ICameraListener * l) { l->on_owned_frame(frame); });
  }

  void emit_metadata(const std::string & name,
      const rs2::frame & frame,
      const CameraDataStamp & stamp)
  {
    auto metadata = collect_metadata(name, frame, stamp);
    hub->dispatch([&](ICameraListener * l) { l->on_frame_metadata(metadata); });
  }

  void emit_derived(DerivedStream & stream,
      const rs2::video_frame & video,
      const CameraDataStamp & source_stamp)
  {
    CameraDataStamp stamp = source_stamp;
    stamp.stream_name = stream.name;
    emit_image(stream.name, stream.coordinate_stream, stream.format, stream.layout, stream.bpp,
        stream.width, stream.height, *stream.pool, stream.dropped, stream.intrinsics,
        stream.depth_scale, video, stamp);
  }

  void emit_pointcloud(const rs2::frameset & set,
      const rs2::video_frame & depth_frame,
      const CameraDataStamp & depth_stamp,
      bool color_fresh)
  {
    const auto & options = config.realsense;
    if (cloud_counter++ % options.pointcloud_every_n != 0) {
      return;
    }
    const bool colored = options.pointcloud_color;
    rs2::frame color_any;
    if (colored) {
      // Strictly the configured color stream of this same frameset; no IR/other fallback.
      for (auto && candidate : set) {
        auto profile = candidate.get_profile();
        if (profile.stream_type() == RS2_STREAM_COLOR &&
            profile.stream_index() == cloud_color->index) {
          color_any = candidate;
          break;
        }
      }
      if (!color_any) {
        note_drop("pointcloud missing color in frameset, count", ++cloud_incomplete);
        return;
      }
      if (!color_fresh) {
        // A texture from a repeated color member would pair the new depth with an old color.
        note_drop("pointcloud repeated color, count", ++cloud_repeated);
        return;
      }
    }
    rs2::video_frame color_frame = color_any.as<rs2::video_frame>();
    auto buffer = cloud_pool->acquire();
    if (!buffer) {
      note_drop("pointcloud pool full, count", ++cloud_dropped);
      return;
    }
    if (colored) {
      cloud->map_to(color_frame);
    }
    rs2::points points = cloud->calculate(depth_frame);
    const std::size_t count = static_cast<std::size_t>(depth->param.width) * depth->param.height;
    if (depth_frame.get_width() != static_cast<int>(depth->param.width) ||
        depth_frame.get_height() != static_cast<int>(depth->param.height) ||
        points.size() != count) {
      throw std::runtime_error("RealSense point cloud size changed unexpectedly");
    }
    ColorSource texture;
    if (colored) {
      if (color_frame.get_bytes_per_pixel() != 3 ||
          color_frame.get_width() != static_cast<int>(cloud_color->param.width) ||
          color_frame.get_height() != static_cast<int>(cloud_color->param.height)) {
        throw std::runtime_error("RealSense color layout changed unexpectedly");
      }
      texture.data = static_cast<const uint8_t *>(color_frame.get_data());
      texture.width = static_cast<uint32_t>(color_frame.get_width());
      texture.height = static_cast<uint32_t>(color_frame.get_height());
      texture.stride = static_cast<std::size_t>(color_frame.get_stride_in_bytes());
      texture.bgr = cloud_color->param.format == "bgr8";
      texture.size = color_frame.get_data_size();
    }
    const auto * vertices = reinterpret_cast<const float *>(points.get_vertices());
    const auto * uv =
        colored ? reinterpret_cast<const float *>(points.get_texture_coordinates()) : nullptr;
    buffer->write_cpu(cloud_layout.size, [&](uint8_t * out, std::size_t size) {
      pack_point_cloud(out, size, vertices, uv, count, colored ? &texture : nullptr);
    });
    CameraPointCloud message;
    message.stamp = depth_stamp;
    message.stamp.stream_name = depth->param.name;  // optical frame of the raw depth
    message.width = depth->param.width;
    message.height = depth->param.height;
    message.point_step = cloud_layout.point_step;
    message.row_step = cloud_layout.row_step;
    message.colored = colored;
    message.fd = buffer->fd;
    message.size = cloud_layout.size;
    message.buffer_owner = buffer;
    hub->dispatch([&](ICameraListener * l) { l->on_pointcloud(message); });
  }

  void handle_video(VideoItem & item)
  {
    rs2::frameset set = item.frame.as<rs2::frameset>();
    std::vector<rs2::video_frame> originals;
    if (set) {
      for (auto && frame : set) {
        if (rs2::video_frame video = frame.as<rs2::video_frame>()) {
          originals.push_back(video);
        }
      }
    } else if (rs2::video_frame video = item.frame.as<rs2::video_frame>()) {
      originals.push_back(video);
    }
    rs2::frame depth_frame;
    CameraDataStamp depth_stamp, color_stamp;
    // Streams with a member in this frameset, and the members that advanced their own stream.
    std::set<const ImageStream *> present, fresh;
    for (auto & video : originals) {
      auto profile = video.get_profile();
      auto found = by_sdk.find({profile.stream_type(), profile.stream_index()});
      if (found == by_sdk.end()) {
        continue;
      }
      auto & stream = *found->second;
      present.insert(&stream);
      CameraDataStamp stamp;
      stamp.stream_name = stream.param.name;
      time_base.convert(video, item.arrival, clock_key(video), stamp);
      // A frameset can repeat the previous member of one stream next to a new member of
      // another stream. The repeat is neither published again nor used by derived outputs.
      if (!is_fresh_member(stream.last, stamp.frame_number, stamp.timestamp)) {
        note_drop(("repeated frame, not published for " + stream.param.name + ", count").c_str(),
            ++stream.repeated);
        continue;
      }
      stream.last = MemberIdentity{true, stamp.frame_number, stamp.timestamp};
      fresh.insert(&stream);
      if (config.realsense.publish_metadata) {
        emit_metadata(stream.param.name, video, stamp);
      }
      emit_image(stream.param.name, "", stream.param.format, stream.layout, stream.bpp,
          stream.param.width, stream.param.height, *stream.pool, stream.dropped, stream.intrinsics,
          stream.param.source == "depth" ? depth_scale : 0.0, video, stamp);
      if (&stream == depth) {
        depth_frame = video;
        depth_stamp = stamp;
      }
      if (&stream == color) {
        color_stamp = stamp;
      }
    }
    if (!set) {
      return;
    }

    // Alignment is judged by the stream it transforms (depth for align_to=color, color for
    // align_to=depth). The reference stream only has to be part of this frameset.
    if (align) {
      const bool to_depth = config.realsense.align_to == "depth";
      const bool source_fresh = fresh.count(to_depth ? color : depth) > 0;
      const bool reference_present = present.count(to_depth ? depth : color) > 0;
      if (source_fresh && reference_present) {
        rs2::frameset aligned_set = align->process(set);
        const rs2_stream wanted = to_depth ? RS2_STREAM_COLOR : RS2_STREAM_DEPTH;
        for (auto && frame : aligned_set) {
          auto profile = frame.get_profile();
          if (profile.stream_type() != wanted) {
            continue;
          }
          rs2::video_frame video = frame.as<rs2::video_frame>();
          if (video) {
            emit_derived(*aligned, video, to_depth ? color_stamp : depth_stamp);
          }
          break;
        }
      }
    }
    if (filtered && depth_frame) {
      rs2::frame current = depth_frame;
      if (spatial) {
        current = spatial->process(current);
      }
      if (temporal) {
        current = temporal->process(current);
      }
      if (hole) {
        current = hole->process(current);
      }
      if (rs2::video_frame video = current.as<rs2::video_frame>()) {
        emit_derived(*filtered, video, depth_stamp);
      }
    }
    if (cloud && depth_frame) {
      emit_pointcloud(set, depth_frame.as<rs2::video_frame>(), depth_stamp,
          fresh.count(cloud_color) > 0);  // cloud_color is null unless the cloud is colored
    }
  }
};
}  // namespace

// --------------------------------------------------------------------------- camera
struct RealSenseCamera::Impl
{
  CameraParam config;
  std::shared_ptr<ListenerHub> hub{std::make_shared<ListenerHub>()};
  std::unique_ptr<rs2::pipeline> pipeline;
  std::shared_ptr<Runtime> runtime;
  bool started{false};
  std::mutex lifecycle_mutex;  // serializes start/stop
};

RealSenseCamera::RealSenseCamera(uint32_t camera_id, std::string serial_number)
  : ICameraDevice(camera_id)
  , serial_number_(std::move(serial_number))
  , impl_(std::make_unique<Impl>())
{
  if (serial_number_.empty()) {
    throw std::invalid_argument("RealSense device needs a serial number");
  }
}
// Always stops the SDK callbacks, closes the queues and joins the workers, also after a
// worker failure already cleared working().
RealSenseCamera::~RealSenseCamera()
{
  stop_camera();
}

// The normalized time domain of every timestamp this device reports: SYSTEM/GLOBAL_TIME
// frames are system-epoch already, HARDWARE_CLOCK frames are anchored to it per sensor.
int64_t RealSenseCamera::now_ns() const
{
  return system_now();
}

void RealSenseCamera::set_param(std::vector<CameraParam> & params)
{
  if (working()) {
    throw std::logic_error("cannot configure running RealSense camera");
  }
  if (params.size() != 1) {
    throw std::invalid_argument("RealSense requires one camera config");
  }
  impl_->config = params.front();
}

bool RealSenseCamera::init()
{
  try {
    // The device identity is pinned by open(); a configured serial may only confirm it.
    if (!impl_->config.serial_number.empty() && impl_->config.serial_number != serial_number_) {
      throw std::invalid_argument("serial_number " + impl_->config.serial_number +
                                  " does not match the opened RealSense device " + serial_number_);
    }
    const auto error = validate_options(impl_->config);
    if (!error.empty()) {
      throw std::invalid_argument(error);
    }
    for (const auto & param : impl_->config.track_params) {
      image_layout(param.width, param.height, param.format);
    }
    return true;
  } catch (const std::exception & error) {
    std::cerr << "[RealSense] configure failed: " << error.what() << std::endl;
    return false;
  }
}

namespace
{
// Re-checks at start that the pinned device is still connected. No index fallback: a
// missing serial fails instead of silently opening whichever device enumerates first.
rs2::device select_device(const rs2::context & context, const std::string & serial_number)
{
  auto devices = context.query_devices();
  for (auto && device : devices) {
    if (info_or_empty(device, RS2_CAMERA_INFO_SERIAL_NUMBER) == serial_number) {
      return device;
    }
  }
  throw std::runtime_error("RealSense device with serial " + serial_number +
                           " not found (disconnected, or check USB permissions)");
}

const ProfileDesc * resolve_motion_profile(const std::vector<ProfileDesc> & profiles,
    const std::string & source,
    uint32_t fps)
{
  for (const auto & p : profiles) {
    if (p.source == source && (fps == 0 || p.fps == fps)) {
      return &p;
    }
  }
  return nullptr;
}
}  // namespace

int RealSenseCamera::start_camera()
{
  if (tls_in_worker) {
    return -1;
  }
  std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
  if (working()) {
    return -1;
  }
  if (impl_->runtime || impl_->pipeline) {
    teardown();
  }
  if (!init()) {
    return -1;
  }
  try {
    const auto & request = impl_->config;
    const auto & options = request.realsense;
    auto runtime = std::make_shared<Runtime>();
    runtime->config = request;
    runtime->hub = impl_->hub;
    runtime->working_flag = &is_working_;

    rs2::context context;
    auto device = select_device(context, serial_number_);
    const DeviceDesc device_desc = describe_device(device);
    if (device_desc.serial_number != serial_number_) {
      throw std::runtime_error("RealSense device serial changed while opening " + serial_number_);
    }
    const auto profiles = discover_profiles(device);
    // Fail on any requested combination the device does not advertise.
    const auto mismatch = validate_against_profiles(request, profiles);
    if (!mismatch.empty()) {
      throw std::invalid_argument(mismatch);
    }

    rs2::config config;
    config.enable_device(device_desc.serial_number);
    config.disable_all_streams();
    for (const auto & param : request.track_params) {
      rs2_stream stream;
      int index;
      source_to_sdk(param.source, stream, index);
      const auto * profile = resolve_video_profile(param, profiles);
      config.enable_stream(stream, index, param.width, param.height,
          static_cast<rs2_format>(profile->sdk_format_id), param.frame_rate);
    }
    const struct
    {
      bool enabled;
      const char * source;
      uint32_t fps;
      rs2_stream stream;
    } motion[] = {{options.enable_accel, "accel", options.accel_fps, RS2_STREAM_ACCEL},
        {options.enable_gyro, "gyro", options.gyro_fps, RS2_STREAM_GYRO},
        {options.enable_pose, "pose", options.pose_fps, RS2_STREAM_POSE}};
    std::size_t expected_streams = request.track_params.size();
    for (const auto & m : motion) {
      if (!m.enabled) {
        continue;
      }
      const auto * profile = resolve_motion_profile(profiles, m.source, m.fps);
      config.enable_stream(m.stream, profile->sdk_stream_index, 0, 0,
          static_cast<rs2_format>(profile->sdk_format_id), static_cast<int>(m.fps));
      ++expected_streams;
    }

    for (const auto & p : profiles) {
      runtime->clock_keys.emplace(std::make_pair(p.sdk_stream, p.sdk_stream_index), p.sensor_index);
    }
    runtime->last_activity.store(steady_now());
    impl_->pipeline = std::make_unique<rs2::pipeline>(context);
    // Published before the SDK can call back so any failure path below tears it down.
    impl_->runtime = runtime;
    // Callback mode: motion/pose samples are delivered one by one. wait/poll_for_frames
    // would expose only the aggregator "last set" and silently decimate IMU data.
    auto selected = impl_->pipeline->start(
        config, [runtime](const rs2::frame & frame) { runtime->on_sdk_frame(frame); });
    impl_->started = true;

    // ---- verify the SDK selected exactly what was requested
    auto streams = selected.get_streams();
    if (streams.size() != expected_streams) {
      throw std::runtime_error("SDK selected a different number of streams than requested");
    }
    std::vector<SelectedDesc> selected_desc;
    std::vector<std::pair<std::string, rs2::stream_profile>> named_profiles;
    for (const auto & param : request.track_params) {
      rs2_stream stream;
      int index;
      source_to_sdk(param.source, stream, index);
      const auto * wanted = resolve_video_profile(param, profiles);
      bool found = false;
      for (const auto & profile : streams) {
        if (profile.stream_type() != stream || profile.stream_index() != index) {
          continue;
        }
        auto video = profile.as<rs2::video_stream_profile>();
        if (!video || video.width() != static_cast<int>(param.width) ||
            video.height() != static_cast<int>(param.height) ||
            video.fps() != static_cast<int>(param.frame_rate) ||
            static_cast<int>(video.format()) != wanted->sdk_format_id) {
          throw std::runtime_error(
              "SDK selected a different profile than requested for " + param.name);
        }
        auto image = std::make_unique<ImageStream>();
        image->param = param;
        image->profile = describe_profile("", profile);
        image->layout = image_layout(param.width, param.height, param.format);
        image->bpp = format_bpp(param.format);
        image->stream = stream;
        image->index = index;
        try {
          image->intrinsics = camera_intrinsics(video);
        } catch (const std::exception & error) {
          // Missing intrinsics are reported as absent; the frame is still published.
          log("intrinsics unavailable for " + param.name + ": " + error.what());
        }
        image->pool = std::make_unique<DmaBufferPool>(
            request.dma_heap, image->layout.size, request.buffer_count);
        runtime->by_sdk[{stream, index}] = image.get();
        if (param.source == "depth") {
          runtime->depth = image.get();
        }
        if (param.source == "color") {
          runtime->color = image.get();
        }
        selected_desc.push_back({param.name, image->profile});
        named_profiles.emplace_back(param.name, profile);
        runtime->images.push_back(std::move(image));
        found = true;
        break;
      }
      if (!found) {
        throw std::runtime_error("SDK did not select stream " + param.name);
      }
    }
    std::vector<MotionIntrinsicsDesc> motion_intrinsics;
    for (const auto & m : motion) {
      if (!m.enabled) {
        continue;
      }
      bool found = false;
      for (const auto & profile : streams) {
        if (profile.stream_type() != m.stream) {
          continue;
        }
        if (m.fps != 0 && profile.fps() != static_cast<int>(m.fps)) {
          continue;
        }
        found = true;
        selected_desc.push_back({m.source, describe_profile("", profile)});
        named_profiles.emplace_back(m.source, profile);
        if (m.stream != RS2_STREAM_POSE) {
          try {
            auto sdk = profile.as<rs2::motion_stream_profile>().get_motion_intrinsics();
            MotionIntrinsicsDesc desc;
            desc.name = m.source;
            for (int r = 0; r < 3; ++r) {
              for (int c = 0; c < 4; ++c) {
                desc.data[r * 4 + c] = sdk.data[r][c];
              }
              desc.noise_variances[r] = sdk.noise_variances[r];
              desc.bias_variances[r] = sdk.bias_variances[r];
            }
            motion_intrinsics.push_back(desc);
          } catch (const std::exception & error) {
            log(std::string("motion intrinsics unavailable for ") + m.source + ": " + error.what());
          }
        }
        break;
      }
      if (!found) {
        throw std::runtime_error(std::string("SDK did not select ") + m.source);
      }
    }

    // ---- depth scale (query_sensors: first<depth_sensor>() throws without a depth sensor)
    if (runtime->depth) {
      for (auto && sensor : selected.get_device().query_sensors()) {
        if (sensor.is<rs2::depth_sensor>()) {
          runtime->depth_scale = sensor.as<rs2::depth_sensor>().get_depth_scale();
          break;
        }
      }
      if (!std::isfinite(runtime->depth_scale) || runtime->depth_scale <= 0.0) {
        throw std::runtime_error("invalid SDK depth scale");
      }
    }

    // ---- derived outputs, never replacing the originals
    std::vector<DerivedDesc> derived_desc;
    auto make_derived = [&](const std::string & name, const std::string & coordinate,
                            const ImageStream & shape_source, const ImageStream & intrinsics_source,
                            double scale) {
      auto derived = std::make_unique<DerivedStream>();
      derived->name = name;
      derived->coordinate_stream = coordinate;
      derived->format = shape_source.param.format;
      derived->width = intrinsics_source.param.width;
      derived->height = intrinsics_source.param.height;
      derived->bpp = shape_source.bpp;
      derived->layout = image_layout(derived->width, derived->height, derived->format);
      derived->intrinsics = intrinsics_source.intrinsics;
      derived->depth_scale = scale;
      derived->pool = std::make_unique<DmaBufferPool>(
          request.dma_heap, derived->layout.size, request.buffer_count);
      return derived;
    };
    if (!options.align_to.empty()) {
      const bool to_depth = options.align_to == "depth";
      const ImageStream & source = to_depth ? *runtime->color : *runtime->depth;
      const ImageStream & target = to_depth ? *runtime->depth : *runtime->color;
      runtime->aligned = make_derived(aligned_name(source.param.name, options.align_to),
          target.param.name, source, target, to_depth ? 0.0 : runtime->depth_scale);
      runtime->align = std::make_unique<rs2::align>(to_depth ? RS2_STREAM_DEPTH : RS2_STREAM_COLOR);
      derived_desc.push_back(
          {runtime->aligned->name, source.param.name, "aligned", target.param.name});
    }
    if (options.depth_spatial_filter || options.depth_temporal_filter ||
        options.depth_hole_filling) {
      runtime->filtered = make_derived(filtered_name(runtime->depth->param.name),
          runtime->depth->param.name, *runtime->depth, *runtime->depth, runtime->depth_scale);
      if (options.depth_spatial_filter) {
        runtime->spatial = std::make_unique<rs2::spatial_filter>();
      }
      if (options.depth_temporal_filter) {
        runtime->temporal = std::make_unique<rs2::temporal_filter>();
      }
      if (options.depth_hole_filling) {
        runtime->hole = std::make_unique<rs2::hole_filling_filter>();
      }
      derived_desc.push_back({runtime->filtered->name, runtime->depth->param.name, "filtered",
          runtime->depth->param.name});
    }
    if (options.enable_pointcloud) {
      for (const auto & image : runtime->images) {
        if (image->param.name == options.pointcloud_depth_stream) {
          runtime->depth = image.get();
        }
        if (options.pointcloud_color && image->param.name == options.pointcloud_color_stream) {
          runtime->cloud_color = image.get();
        }
      }
      runtime->cloud_layout = pointcloud_layout(
          runtime->depth->param.width, runtime->depth->param.height, options.pointcloud_color);
      runtime->cloud_pool = std::make_unique<DmaBufferPool>(
          request.dma_heap, runtime->cloud_layout.pool_size, options.pointcloud_buffer_count);
      runtime->cloud = std::make_unique<rs2::pointcloud>();
      // SDK occlusion removal can zero valid depth vertices when mapped to color.
      // Keep XYZ geometry identical to raw depth for both XYZ and XYZRGB output.
      runtime->cloud->set_option(RS2_OPTION_FILTER_MAGNITUDE, 1.0f);  // SDK "Off"
    }

    // ---- extrinsics between every ordered pair of selected streams (SDK may throw per pair)
    CameraDeviceInfo info;
    for (const auto & from : named_profiles) {
      for (const auto & to : named_profiles) {
        if (from.first == to.first) {
          continue;
        }
        try {
          auto sdk = from.second.get_extrinsics_to(to.second);
          CameraCalibration calibration;
          calibration.from_stream = from.first;
          calibration.to_stream = to.first;
          for (int i = 0; i < 9; ++i) {
            calibration.rotation[i] = sdk.rotation[i];
          }
          for (int i = 0; i < 3; ++i) {
            calibration.translation[i] = sdk.translation[i];
          }
          info.extrinsics.push_back(calibration);
        } catch (const std::exception & error) {
          log("extrinsics " + from.first + "->" + to.first + " unavailable: " + error.what());
        }
      }
    }
    info.capabilities_json = capabilities_json(device_desc, profiles, selected_desc,
        motion_intrinsics, derived_desc, runtime->depth_scale, info.extrinsics);
    for (const auto & image : runtime->images) {
      std::cout << "[RealSense] " << device_desc.serial_number << " " << image->param.name << " "
                << image->param.width << "x" << image->param.height << "@"
                << image->param.frame_rate << " " << image->param.format << std::endl;
    }
    impl_->hub->dispatch([&](ICameraListener * l) { l->on_device_info(info); });

    // ---- start consumers; queued callbacks (bounded) are drained from here on
    runtime->last_activity.store(steady_now());
    is_working_ = true;
    Runtime * rt = runtime.get();
    rt->workers.emplace_back([rt] { rt->run_worker(rt->video_queue, &Runtime::handle_video); });
    if (options.enable_accel) {
      rt->workers.emplace_back([rt] { rt->run_worker(rt->accel_queue, &Runtime::handle_motion); });
    }
    if (options.enable_gyro) {
      rt->workers.emplace_back([rt] { rt->run_worker(rt->gyro_queue, &Runtime::handle_motion); });
    }
    if (options.enable_pose) {
      rt->workers.emplace_back([rt] { rt->run_worker(rt->pose_queue, &Runtime::handle_pose); });
    }
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "[RealSense] start failed: " << error.what() << std::endl;
    teardown();
    return -1;
  }
}

int RealSenseCamera::stop_camera()
{
  if (tls_in_worker) {
    // A listener callback runs on a worker thread; joining it from itself would deadlock.
    log("stop_camera() ignored when called from a listener callback");
    return -1;
  }
  std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
  teardown();
  return 0;
}

// Caller holds the lifecycle mutex. Safe to call repeatedly and after a partial start.
void RealSenseCamera::teardown()
{
  is_working_ = false;
  auto runtime = impl_->runtime;
  // 1. Stop accepting: late SDK callbacks return immediately.
  if (runtime) {
    runtime->accepting.store(false, std::memory_order_release);
  }
  // 2. Stop the SDK so no new callbacks are issued. Callbacks never block (queues drop).
  if (impl_->pipeline && impl_->started) {
    try {
      impl_->pipeline->stop();
    } catch (const std::exception & error) {
      std::cerr << "[RealSense] stop: " << error.what() << std::endl;
    }
  }
  impl_->started = false;
  // 3. Close queues (drops pending SDK frames) and join the workers.
  if (runtime) {
    runtime->close_queues();
    for (auto & worker : runtime->workers) {
      if (worker.joinable()) {
        worker.join();
      }
    }
    runtime->workers.clear();
  }
  // 4. Release the pipeline (destroys the SDK callback and its Runtime reference).
  impl_->pipeline.reset();
  impl_->runtime.reset();
}
void RealSenseCamera::add_listener(ICameraListener * listener)
{
  impl_->hub->add(listener);
}
void RealSenseCamera::remove_listener(ICameraListener * listener)
{
  if (working()) {
    throw std::logic_error("stop RealSense before removing listeners");
  }
  impl_->hub->remove(listener);
}
}  // namespace qrb_camera
