/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// Merged from the IQ9 and IQ10 qrb_ros_camera nodes (IQ10 2.0.3 as the base). Changes:
//   - no CameraType: the backend comes from plugin_discovery (`camera_backend` parameter,
//     empty = configured default; `camera_type` is a deprecated alias) and the node never
//     constructs one;
//   - the time offset uses the camera's own clock (CameraManager::device_now_ns()) instead
//     of CLOCK_BOOTTIME (IQ9) or QTimer (IQ10) chosen at build time, and is computed after
//     create_camera(), when the camera (and so its clock) is known;
//   - register_callback / start_camera failures throw, like the other construction steps;
//   - the parameters are parsed in two phases: the selection (backend, camera_id,
//     serial_number) before the CameraManager exists, the stream configuration of the
//     backend actually opened afterwards;
//   - a RealSense backend gets its own stream rules and publishers (owned DMA frames,
//     intrinsics/depth scale, motion/pose/metadata/device info/extrinsics, point cloud and
//     derived images); its timestamps are already in the system epoch (offset 0).

#include "qrb_ros_camera/camera_node.hpp"

#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <utility>

#include "qrb_ros_camera/frame_conversion.hpp"

namespace qrb_ros
{
namespace camera
{
CameraNode::CameraNode(const rclcpp::NodeOptions & options) : rclcpp::Node("camera_node", options)
{
  RCLCPP_INFO(this->get_logger(), "QRB Camera Node start");

  configure_ = std::make_shared<ConfigureParser>(this);
  if (!configure_->init_selection()) {
    RCLCPP_ERROR(this->get_logger(), "QRB Camera Node configure fail...");
    throw std::runtime_error("QRB Camera Node: configuration failed");
  }

  open_camera();
  init_publishers();

  if (realsense_) {
    // RealSenseCamera::now_ns() and its frame timestamps are in the system epoch already:
    // no periodic offset for wall time (use_sim_time maps the arrival time per message).
    time_offset_ = 0;
    time_offset_valid_ = true;
  } else {
    calculate_offset();
    // Keep following the camera clock: see time_offset_ in camera_node.hpp.
    offset_timer_ =
        this->create_wall_timer(std::chrono::seconds(1), [this]() { calculate_offset(); });
  }

  start_camera();

  RCLCPP_INFO(this->get_logger(), "QRB Camera Node init success");
}

CameraNode::~CameraNode()
{
  if (offset_timer_) {
    offset_timer_->cancel();  // it calls into manager_
  }
  // Stops and destroys the camera (and unloads the backends) while the publishers still exist.
  manager_.reset();
}

void CameraNode::open_camera()
{
  // A named backend replaces the configuration: only that one is loaded.
  const std::string & backend = configure_->get_camera_backend();
  std::vector<std::string> manual;
  if (!backend.empty()) {
    manual.push_back(backend);
  }
  manager_ = std::make_unique<qrb_camera::CameraManager>(manual);

  // The canonical name of the backend the request refers to (the default, a backend name or
  // an exact plugin name; case-sensitive), before anything depends on it: the camera_id
  // default and index vs device-id selection.
  const std::string target = manager_->resolve_backend(backend);
  if (target.empty()) {
    throw std::runtime_error(
        "QRB Camera Node: camera backend '" +
        (backend.empty() ? manager_->default_backend() + "' (default)" : backend + "'") +
        " is not loaded (see the CameraManager summary above; pluginlib-detect -d camera "
        "shows the installed backends)");
  }
  // An unset camera_id is 0 for RealSense and an error for other backends.
  if (!configure_->resolve_camera_id(target)) {
    throw std::runtime_error("QRB Camera Node: configuration failed (camera_id)");
  }
  const uint32_t camera_id = configure_->get_camera_id();
  const std::string serial = configure_->get_serial_number();
  std::string device;
  if (!serial.empty()) {
    // An explicit device id overrides camera_id as selector (camera_id still names the
    // topics). An unknown id fails: no fallback to camera_id or another backend.
    device = serial;
    camera_index_ = manager_->create_camera(device, backend);
  } else {
    if (target == kRealSenseBackend) {
      // camera_id is the index into the RealSense devices, in the backend's order; open the
      // listed (serial number) id so the device identity is pinned.
      std::vector<qrb_camera::CameraEntry> devices;
      for (const auto & entry : manager_->list_cameras()) {
        if (entry.backend == target) {
          devices.push_back(entry);
        }
      }
      if (camera_id >= devices.size()) {
        throw std::runtime_error("QRB Camera Node: RealSense camera_id " +
                                 std::to_string(camera_id) + " out of range (" +
                                 std::to_string(devices.size()) +
                                 " device(s) listed); set serial_number or a valid camera_id");
      }
      device = devices[camera_id].id;
      RCLCPP_INFO(this->get_logger(), "RealSense camera_id %u -> device '%s' (%s)", camera_id,
          device.c_str(), devices[camera_id].description.c_str());
      camera_index_ = manager_->create_camera(device, backend);
    } else {
      camera_index_ = manager_->create_camera(camera_id, backend);
    }
  }
  if (camera_index_ < 0) {
    throw std::runtime_error(
        "QRB Camera Node: create_camera failed (see the CameraManager "
        "messages above; pluginlib-detect -d camera shows the configuration)");
  }

  // Phase 2: the stream parameters of the backend actually opened.
  const std::string actual = manager_->camera_backend(camera_index_);
  if (actual != target) {
    throw std::runtime_error("QRB Camera Node: backend '" + actual + "' opened for '" +
                             (backend.empty() ? std::string("<default>") : backend) +
                             "', expected '" + target + "'");
  }
  if (!configure_->init_streams(actual)) {
    RCLCPP_ERROR(this->get_logger(), "QRB Camera Node configure fail...");
    throw std::runtime_error("QRB Camera Node: configuration failed");
  }
  realsense_ = configure_->is_realsense();

  auto & configure = configure_->get_camera_param();
  configure.camera_type = actual;
  if (!device.empty()) {
    configure.serial_number = device;  // the pinned identity the backend must match
  }
  RCLCPP_INFO(this->get_logger(), "camera %d on backend '%s'%s%s", configure.camera_id,
      configure.camera_type.c_str(), device.empty() ? "" : ", device ", device.c_str());
}

void CameraNode::init_publishers()
{
  const auto & configure = configure_->get_camera_param();
  const int queue_depth = declare_parameter("queue_depth", realsense_ ? 4 : 50);
  if (queue_depth < 1 || queue_depth > 64) {
    throw std::runtime_error("QRB Camera Node: queue_depth must be 1..64");
  }
  if (realsense_ && static_cast<uint32_t>(queue_depth) >= configure.buffer_count) {
    RCLCPP_WARN(get_logger(), "queue_depth >= buffer_count: retained frames may exhaust the pool");
  }

  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  stream_ts_.resize(configure.stream_size);
  camera_infos_.resize(configure.stream_size);
  depth_scale_publishers_.resize(configure.stream_size);
  depth_scales_.resize(configure.stream_size, 0.0);

  std::string name = "cam" + std::to_string(configure.camera_id) + "_";

  for (int i = 0; i < configure.stream_size; i++) {
    auto img_publisher = this->create_publisher<IMAGE_TOPIC_TYPE>(
        name + configure.stream_names[i], queue_depth, pub_options);

    auto info_publisher = this->create_publisher<CAMERA_INFO_TOPIC_TYPE>(
        name + configure.stream_names[i] + "_camera_info", queue_depth, pub_options);

    color_image_pub_vector_.push_back(img_publisher);
    color_camera_info_pub_vector_.push_back(info_publisher);

    stream_ts_[i].stream_name = configure.stream_names[i];

    if (!realsense_ && !configure_->get_camera_info(configure.stream_widths[i],
                           configure.stream_heights[i], camera_infos_[i])) {
      throw std::runtime_error("QRB Camera Node: camera_info unavailable");
    }
    if (realsense_ && configure.stream_sources[i] == "depth") {
      rclcpp::PublisherOptions scale_options;
      scale_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      depth_scale_publishers_[i] = create_publisher<std_msgs::msg::Float64>(
          name + configure.stream_names[i] + "_depth_scale",
          rclcpp::QoS(1).reliable().transient_local(), scale_options);
    }
  }

  if (realsense_) {
    init_realsense_publishers(queue_depth);
  }
}

void CameraNode::start_camera()
{
  auto & configure = configure_->get_camera_param();
  if (!manager_->set_camera_parameter(camera_index_, configure)) {
    throw std::runtime_error("QRB Camera Node: set_camera_parameter failed");
  }

  using namespace std::placeholders;
  auto image_cb = std::bind(&CameraNode::publish_image, this, _1);
  if (!manager_->register_callback(camera_index_, image_cb)) {
    throw std::runtime_error("QRB Camera Node: register_callback failed");
  }

  if (realsense_) {
    qrb_camera::CameraDataCallbacks callbacks;
    callbacks.motion = [this](const auto & frame) { publish_motion(frame); };
    callbacks.pose = [this](const auto & frame) { publish_pose(frame); };
    callbacks.metadata = [this](const auto & metadata) { publish_metadata(metadata); };
    callbacks.device_info = [this](const auto & info) { publish_device_info(info); };
    callbacks.pointcloud = [this](const auto & frame) { publish_pointcloud(frame); };
    callbacks.error = [this]() {
      RCLCPP_ERROR(get_logger(),
          "RealSense acquisition failed; see backend logs. Stop/recreate the camera from "
          "the control thread to recover; automatic reconnect is not enabled.");
    };
    if (!manager_->register_data_callbacks(camera_index_, std::move(callbacks))) {
      throw std::runtime_error("QRB Camera Node: register_data_callbacks failed");
    }
  }

  if (!manager_->start_camera(camera_index_)) {
    throw std::runtime_error(
        "QRB Camera Node: start_camera failed (check device, profiles and permissions)");
  }
}

// offset = ROS now - camera clock now. The camera's clock is whatever its frame timestamps
// use (QMMF: CLOCK_BOOTTIME, QCarCam: QTimer); the backend reports it, the node does not
// need to know which one it is.
//
// Called once at start and then every second. The offset is not constant: time
// synchronization slews the system clock (tens of ppm; 33 ppm measured on IQ10, i.e.
// ~120 ms per hour against the QTimer) and may step it (first sync after boot). A change of
// more than 1 ms between two calls means the system clock was stepped: logged as a warning.
// Not used for RealSense (system-epoch timestamps, offset 0).
void CameraNode::calculate_offset()
{
  const int64_t device_time = manager_->device_now_ns(camera_index_);
  if (device_time < 0) {
    if (!time_offset_valid_) {
      RCLCPP_ERROR(this->get_logger(),
          "invalid camera clock time %ld, skip offset calculation (timestamps are not converted)",
          device_time);
    }
    return;  // keep the last valid offset
  }

  const int64_t cur_ros_time = (this->get_clock()->now()).nanoseconds();
  const int64_t offset = cur_ros_time - device_time;
  const int64_t previous = time_offset_.exchange(offset);

  if (!time_offset_valid_) {
    time_offset_valid_ = true;
    RCLCPP_INFO(this->get_logger(), "camera clock: %ld ros time: %ld time offset: %ld ns",
        device_time, cur_ros_time, offset);
  } else if (std::llabs(offset - previous) > 1000000) {
    RCLCPP_WARN(this->get_logger(),
        "time offset changed by %ld us (system clock stepped?): %ld -> %ld ns",
        (offset - previous) / 1000, previous, offset);
  } else {
    RCLCPP_DEBUG(
        this->get_logger(), "time offset %ld ns (drift %ld ns/s)", offset, offset - previous);
  }
}

// current_frame_timestamp is in the camera clock (time_offset_ converts it to ROS time).
void CameraNode::show_fps(const std::string & name,
    const std::string & format,
    int64_t & latency,
    uint64_t & last_record_timestamp,
    uint64_t current_frame_timestamp,
    int64_t & frame_count,
    int height,
    int width,
    int stride,
    int slice,
    int frame_id)
{
  int64_t cur_system_time = (this->get_clock()->now()).nanoseconds();

  if (frame_count == 0 || current_frame_timestamp <= last_record_timestamp) {
    frame_count = 1;
    latency = cur_system_time - static_cast<int64_t>(current_frame_timestamp) - time_offset_.load();
    last_record_timestamp = current_frame_timestamp;
    return;
  }

  frame_count++;
  latency += cur_system_time - static_cast<int64_t>(current_frame_timestamp) - time_offset_.load();

  uint64_t diff = current_frame_timestamp - last_record_timestamp;

  uint64_t period = 5ULL * 1000000000ULL;

  if (diff > period) {
    double fps = (double)(frame_count * 1000000000) / (double)diff;

    int64_t average_latency = (latency / frame_count) / 1000;

    RCLCPP_INFO(this->get_logger(),
        "name: %s, fmt %s, w x h[%d x %d], stride x slice[%d x %d] "
        "frame_id %d, frameCnt %" PRId64
        ", "
        "Fps: %.4lf, ts %" PRIu64 " ns, latency %" PRId64 " us",
        name.c_str(), format.c_str(), width, height, stride, slice, frame_id, frame_count, fps,
        current_frame_timestamp, average_latency);

    frame_count = 0;
  }
}

void CameraNode::publish_image(std::unique_ptr<qrb_camera::CameraFrame> frame)
{
  RCLCPP_DEBUG(
      this->get_logger(), "camera node publish image call: %s", frame->stream_name.c_str());

  int stream_index = -1;
  const auto & configure = configure_->get_camera_param();

  for (int i = 0; i < configure.stream_size; i++) {
    if (configure.stream_names[i] == frame->stream_name) {
      stream_index = i;
      break;
    }
  }

  if (stream_index == -1 && realsense_ && derived_publishers_.count(frame->stream_name)) {
    publish_derived(*frame);
    return;
  }
  if (stream_index == -1) {
    RCLCPP_ERROR(this->get_logger(), "unknown stream name: %s", frame->stream_name.c_str());
    return;
  }

  publish_color_image(stream_index, std::move(frame));
}

void CameraNode::publish_color_image(int stream_index,
    std::unique_ptr<qrb_camera::CameraFrame> frame)
{
  if (realsense_) {
    publish_realsense_image(stream_index, std::move(frame));
    return;
  }

  auto info = std::make_unique<CAMERA_INFO_TOPIC_TYPE>(camera_infos_[stream_index]);

  show_fps(frame->stream_name, frame->format, stream_ts_[stream_index].latency,
      stream_ts_[stream_index].timestamp, frame->timestamp, stream_ts_[stream_index].frame_count,
      frame->height, frame->width, frame->stride, frame->slice, frame->frame_id);

  auto msg = convert_camera_frame_to_msg(std::move(frame));

  info->header = msg->header;

  color_image_pub_vector_[stream_index]->publish(std::move(msg));
  color_camera_info_pub_vector_[stream_index]->publish(std::move(info));
}

// Owned RealSense frame: the published DmaBuffer keeps the pool lease; CameraInfo comes from
// the actual SDK profile intrinsics; the depth scale is latched once per change.
void CameraNode::publish_realsense_image(int stream_index,
    std::unique_ptr<qrb_camera::CameraFrame> frame)
{
  try {
    if (!frame->buffer_owner ||
        (frame->intrinsics && (frame->intrinsics->width != frame->width ||
                                  frame->intrinsics->height != frame->height))) {
      throw std::runtime_error("RealSense frame missing ownership or mismatched intrinsics");
    }
    std::unique_ptr<CAMERA_INFO_TOPIC_TYPE> info;
    if (frame->intrinsics) {
      info = std::make_unique<CAMERA_INFO_TOPIC_TYPE>(make_camera_info(*frame->intrinsics));
    }
    auto msg = convert_camera_frame_to_msg(std::make_unique<qrb_camera::CameraFrame>(*frame));
    const int64_t stamp =
        static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
    show_fps(frame->stream_name, frame->format, stream_ts_[stream_index].latency,
        stream_ts_[stream_index].timestamp, stamp, stream_ts_[stream_index].frame_count,
        frame->height, frame->width, frame->stride, frame->slice, frame->frame_id);
    if (info) {
      info->header = msg->header;
    }
    if (depth_scale_publishers_[stream_index] &&
        depth_scales_[stream_index] != frame->depth_scale) {
      if (!std::isfinite(frame->depth_scale) || frame->depth_scale <= 0) {
        throw std::runtime_error("invalid RealSense depth scale");
      }
      std_msgs::msg::Float64 scale;
      scale.data = frame->depth_scale;
      depth_scale_publishers_[stream_index]->publish(scale);
      depth_scales_[stream_index] = scale.data;
    }
    color_image_pub_vector_[stream_index]->publish(std::move(msg));
    if (info) {
      color_camera_info_pub_vector_[stream_index]->publish(std::move(info));
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "frame publish: %s", error.what());
  }
}

std::unique_ptr<qrb_ros::transport::type::Image> CameraNode::convert_camera_frame_to_msg(
    std::unique_ptr<qrb_camera::CameraFrame> frame)
{
  if (realsense_) {
    // System-epoch timestamps: offset 0 for wall time; with use_sim_time the arrival time
    // maps the frame to ROS time.
    int64_t offset = time_offset_.load();
    if (get_clock()->ros_time_is_active()) {
      offset = now().nanoseconds() - frame->arrival_timestamp;
    }
    const auto frame_id =
        "cam" + std::to_string(configure_->get_camera_param().camera_id) + "_" +
        (frame->coordinate_stream.empty() ? frame->stream_name : frame->coordinate_stream) +
        "_optical_frame";
    return make_image(*frame, frame_id, offset);
  }

  auto image_handler = std::make_unique<qrb_ros::transport::type::Image>();

  int64_t raw_ts = frame->timestamp + time_offset_.load();
  if (raw_ts < 0) {
    RCLCPP_WARN_ONCE(this->get_logger(), "timestamp underflow, clamping to 0");
    raw_ts = 0;
  }
  auto ts = static_cast<uint64_t>(raw_ts);
  image_handler->header.stamp.sec = static_cast<int32_t>(ts / 1000000000ULL);
  image_handler->header.stamp.nanosec = static_cast<uint32_t>(ts % 1000000000ULL);

  image_handler->header.frame_id =
      "cam" + std::to_string(configure_->get_camera_param().camera_id) + "_" + frame->stream_name;

  image_handler->width = frame->width;
  image_handler->height = frame->height;

  image_handler->encoding = frame->format;

  auto dma_buf = std::make_shared<lib_mem_dmabuf::DmaBuffer>(frame->fd, frame->size);
  dma_buf->set_auto_release(false);

  image_handler->dmabuf = dma_buf;

  return image_handler;
}

}  // namespace camera
}  // namespace qrb_ros

// Register as rclcpp component, supports composition (component_container loading)
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::camera::CameraNode)
