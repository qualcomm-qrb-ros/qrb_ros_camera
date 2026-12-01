/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include "qrb_ros_camera/configure_parser.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <set>
#include <stdexcept>
#include <utility>

#include "qrb_camera/realsense_support.hpp"

namespace qrb_ros
{
namespace camera
{
namespace
{
std::string trim(std::string s)
{
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
  s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
  return s;
}

std::string trim_lower(std::string s)
{
  s = trim(std::move(s));
  std::transform(s.begin(), s.end(), s.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}
}  // namespace

ConfigureParser::ConfigureParser(rclcpp::Node * node_handler) : node_handler_(node_handler) {}

bool ConfigureParser::init()
{
  // Outside CameraNode there is no CameraManager: the requested name is taken as the
  // canonical one (only exactly "realsense" gets the RealSense rules), and the legacy
  // (non-RealSense) stream rules apply when none is selected.
  return init_selection() && init_streams(camera_backend_);
}

// Phase 1: what the CameraManager needs before a camera is opened.
bool ConfigureParser::init_selection()
{
  if (selected_) {
    RCLCPP_ERROR(node_handler_->get_logger(), "camera selection already parsed");
    return false;
  }
  try {
    camera_ = qrb_camera::CameraConfigure{};
    realsense_ = false;
    init_ = false;
    camera_id_set_ = false;

    // Which camera backend (plugin_discovery BACKEND name, case-sensitive), e.g. "qmmf",
    // "qcarcam" or "realsense"; only surrounding blanks are removed. Empty (the default): the
    // first backend of the plugin_discovery configuration. The node does not know the valid
    // names; an unknown one fails in create_camera() with the list of loaded backends.
    const std::string backend =
        trim(node_handler_->declare_parameter("camera_backend", std::string()));
    // Deprecated alias of camera_backend kept for existing RealSense/QCarCam configurations
    // (case-insensitive, mapped to the lower-case plugin names).
    const std::string legacy =
        trim_lower(node_handler_->declare_parameter("camera_type", std::string()));
    if (!legacy.empty()) {
      if (legacy != kRealSenseBackend && legacy != "qcarcam") {
        throw std::invalid_argument(
            "camera_type (deprecated) must be qcarcam or realsense; use camera_backend");
      }
      if (!backend.empty() && backend != legacy) {
        throw std::invalid_argument("camera_type '" + legacy +
            "' conflicts with camera_backend '" + backend + "'");
      }
      RCLCPP_WARN(node_handler_->get_logger(),
          "camera_type is deprecated, use camera_backend:=%s", legacy.c_str());
    }
    camera_backend_ = backend.empty() ? legacy : backend;

    // The backend's camera id (QMMF camera id, QCarCam inputId, RealSense enumeration index)
    // and the camN_ prefix of every topic/frame id. An explicit value must be >= 0. Unset:
    // 0 for RealSense; required (upstream rule) for every other backend. The requested name
    // may be an alias (e.g. the plugin name), so the decision waits for the canonical
    // backend name (resolve_camera_id(), init_streams()).
    const auto & overrides =
        node_handler_->get_node_parameters_interface()->get_parameter_overrides();
    camera_id_set_ = overrides.find("camera_id") != overrides.end();
    camera_.camera_id = node_handler_->declare_parameter("camera_id", -1);
    if (camera_id_set_ && camera_.camera_id < 0) {
      throw std::invalid_argument("camera id is error param (camera_id must be >= 0)");
    }
    // Device id that overrides camera_id as selector (RealSense: the serial number). Unknown
    // ids fail; there is no fallback to camera_id.
    camera_.serial_number = node_handler_->declare_parameter("serial_number", std::string());
    // Filled in with the backend actually used by init_streams().
    camera_.camera_type = camera_backend_;
    selected_ = true;
    return true;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node_handler_->get_logger(), "camera configuration: %s", error.what());
    return false;
  }
}

// Phase 2: the stream configuration of the backend actually used.
bool ConfigureParser::init_streams(const std::string & backend)
{
  if (!selected_ || init_) {
    RCLCPP_ERROR(node_handler_->get_logger(),
        selected_ ? "camera streams already parsed" : "camera selection not parsed");
    return false;
  }
  try {
    // The canonical name of the backend actually used. Whether it matches the requested
    // name (or alias) is the CameraManager's exact lookup, not the parser's.
    const std::string effective = trim(backend);
    if (!resolve_camera_id(effective)) {
      return false;
    }
    realsense_ = effective == kRealSenseBackend;
    camera_.camera_type = effective;
    if (realsense_) {
      parse_realsense_streams();
    } else if (!parse_default_streams()) {
      realsense_ = false;
      return false;
    }
    init_ = true;
    return true;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node_handler_->get_logger(), "camera configuration: %s", error.what());
    realsense_ = false;
    init_ = false;
    return false;
  }
}

bool ConfigureParser::resolve_camera_id(const std::string & backend)
{
  if (camera_id_set_) {
    return true;
  }
  if (backend == kRealSenseBackend) {
    camera_.camera_id = 0;  // the first listed RealSense device
    return true;
  }
  RCLCPP_ERROR(node_handler_->get_logger(),
      "camera id is error param (camera_id is required for backend '%s')",
      backend.empty() ? "<default>" : backend.c_str());
  return false;
}

void ConfigureParser::parse_realsense_streams()
{
  camera_.stream_size = node_handler_->declare_parameter("stream_size", 1);
  camera_.stream_names =
      node_handler_->declare_parameter("stream_name", std::vector<std::string>());
  if (camera_.stream_size < 0 || camera_.stream_size > 8 ||
      camera_.stream_names.size() != static_cast<size_t>(camera_.stream_size)) {
    throw std::invalid_argument("invalid stream_size (0..8) or stream_name count");
  }
  camera_.dma_heap = node_handler_->declare_parameter("dma_heap", "/dev/dma_heap/system");
  const int count = node_handler_->declare_parameter("buffer_count", 8);
  if (count < 1 || count > 64 || camera_.dma_heap.empty()) {
    throw std::invalid_argument("buffer_count must be 1..64 and dma_heap must be nonempty");
  }
  camera_.buffer_count = count;

  auto & options = camera_.realsense;
  options.enable_accel = node_handler_->declare_parameter("enable_accel", false);
  options.enable_gyro = node_handler_->declare_parameter("enable_gyro", false);
  options.enable_pose = node_handler_->declare_parameter("enable_pose", false);
  auto frequency = [&](const std::string & name) {
    const int value = node_handler_->declare_parameter(name, 0);
    if (value < 0 || value > 1000) {
      throw std::invalid_argument(name + " must be 0..1000");
    }
    return static_cast<uint32_t>(value);
  };
  options.accel_fps = frequency("accel_fps");
  options.gyro_fps = frequency("gyro_fps");
  options.pose_fps = frequency("pose_fps");
  options.publish_metadata = node_handler_->declare_parameter("publish_metadata", true);
  options.enable_pointcloud = node_handler_->declare_parameter("enable_pointcloud", false);
  options.pointcloud_color = node_handler_->declare_parameter("pointcloud_color", false);
  const int every = node_handler_->declare_parameter("pointcloud_every_n", 1);
  const int buffers = node_handler_->declare_parameter("pointcloud_buffer_count", 4);
  if (every < 1 || every > 1000 || buffers < 1 || buffers > 64) {
    throw std::invalid_argument("invalid pointcloud_every_n or pointcloud_buffer_count");
  }
  options.pointcloud_every_n = every;
  options.pointcloud_buffer_count = buffers;
  options.pointcloud_depth_stream =
      node_handler_->declare_parameter("pointcloud_depth_stream", "depth");
  options.pointcloud_color_stream =
      node_handler_->declare_parameter("pointcloud_color_stream", "color");
  options.align_to = node_handler_->declare_parameter("align_to", "");
  if (!options.align_to.empty() && options.align_to != "depth" && options.align_to != "color") {
    throw std::invalid_argument("align_to must be empty, depth or color");
  }
  options.depth_spatial_filter = node_handler_->declare_parameter("depth_spatial_filter", false);
  options.depth_temporal_filter =
      node_handler_->declare_parameter("depth_temporal_filter", false);
  options.depth_hole_filling = node_handler_->declare_parameter("depth_hole_filling", false);
  if (camera_.stream_size == 0 && !options.enable_accel && !options.enable_gyro &&
      !options.enable_pose) {
    throw std::invalid_argument("at least one image/motion/pose stream must be enabled");
  }

  std::set<std::string> names, sources;
  for (const auto & name : camera_.stream_names) {
    if (name.empty() || !names.insert(name).second) {
      throw std::invalid_argument("stream names must be nonempty and unique");
    }
    const int width = node_handler_->declare_parameter(name + ".width", 640);
    const int height = node_handler_->declare_parameter(name + ".height", 480);
    const int fps = node_handler_->declare_parameter(name + ".fps", 30);
    if (width < 1 || width > 16384 || height < 1 || height > 16384 || fps < 1 || fps > 240) {
      throw std::invalid_argument("invalid stream dimensions or fps");
    }
    const auto source = node_handler_->declare_parameter(name + ".source", name);
    const auto default_format = source == "depth" ? "16UC1" : source == "color" ? "rgb8" : "mono8";
    const auto format = node_handler_->declare_parameter(name + ".format", default_format);
    if (!qrb_camera::realsense::encoding_allowed(source, format) ||
        !sources.insert(source).second) {
      throw std::invalid_argument("invalid/duplicate RealSense source or format");
    }
    camera_.stream_sources.push_back(source);
    camera_.stream_formats.push_back(format);
    camera_.stream_widths.push_back(width);
    camera_.stream_heights.push_back(height);
    camera_.stream_fps.push_back(fps);
    camera_.stream_type.push_back(qrb_camera::StreamType::Track);
  }

  // Full SDK-free validation (reserved/derived topic names, cloud/alignment dependencies)
  // before any publisher is created.
  qrb_camera::CameraParam param;
  param.serial_number = camera_.serial_number;
  param.dma_heap = camera_.dma_heap;
  param.buffer_count = camera_.buffer_count;
  param.realsense = camera_.realsense;
  for (int i = 0; i < camera_.stream_size; ++i) {
    qrb_camera::StreamParam stream{};
    stream.name = camera_.stream_names[i];
    stream.source = camera_.stream_sources[i];
    stream.format = camera_.stream_formats[i];
    stream.width = camera_.stream_widths[i];
    stream.height = camera_.stream_heights[i];
    stream.frame_rate = camera_.stream_fps[i];
    param.track_params.push_back(stream);
  }
  const auto error = qrb_camera::realsense::validate_options(param);
  if (!error.empty()) {
    throw std::invalid_argument(error);
  }
  // RealSense publishes the intrinsics of the actual SDK profile; no YAML calibration.
  (void)node_handler_->declare_parameter("camera_info_path", "");
}

// Upstream (QMMF/QCarCam/other backends) stream rules: nv12 streams plus camera_info YAML.
bool ConfigureParser::parse_default_streams()
{
  int stream_size = node_handler_->declare_parameter("stream_size", 1);

  auto stream_name = node_handler_->declare_parameter("stream_name", std::vector<std::string>());

  if (stream_size < 0 || stream_name.size() != static_cast<size_t>(stream_size)) {
    RCLCPP_ERROR(node_handler_->get_logger(), "stream_name's size not equal stream_size");
    return false;
  }

  camera_.stream_names.reserve(stream_size);
  camera_.stream_formats.reserve(stream_size);
  camera_.stream_widths.reserve(stream_size);
  camera_.stream_heights.reserve(stream_size);
  camera_.stream_type.reserve(stream_size);

  std::string camera_info = node_handler_->declare_parameter("camera_info_path", "");

  for (int i = 0; i < stream_size; i++) {
    uint32_t height = node_handler_->declare_parameter(stream_name[i] + ".height", 1080);
    uint32_t width = node_handler_->declare_parameter(stream_name[i] + ".width", 1920);
    uint32_t fps = node_handler_->declare_parameter(stream_name[i] + ".fps", 30);

    std::string format = "nv12";

    camera_.stream_names.push_back(stream_name[i]);
    camera_.stream_formats.push_back(format);
    camera_.stream_widths.push_back(width);
    camera_.stream_heights.push_back(height);
    camera_.stream_fps.push_back(fps);

    camera_.stream_type.push_back(qrb_camera::StreamType::Track);
  }

  camera_.stream_size = stream_size;

  qrb_camera::CameraIntrinsicParam param;
  bool ret = load_camera_info_param(camera_info, param);
  if (!ret) {
    RCLCPP_ERROR(node_handler_->get_logger(), "load_camera_info_param failed");
    return false;
  }

  camera_.camera_intrinsic_params.push_back(param);
  return true;
}

qrb_camera::CameraConfigure & ConfigureParser::get_camera_param()
{
  return camera_;
}

bool ConfigureParser::get_camera_info(const uint32_t width,
    const uint32_t height,
    sensor_msgs::msg::CameraInfo & camera_info)
{
  if (!init_) {
    RCLCPP_ERROR(node_handler_->get_logger(), "please call init at first");
    return false;
  }
  if (camera_.camera_intrinsic_params.empty()) {
    RCLCPP_ERROR(node_handler_->get_logger(), "no camera_info calibration loaded");
    return false;
  }

  auto param = camera_.camera_intrinsic_params[0];

  camera_info.width = width;
  camera_info.height = height;

  double scale_x = static_cast<double>(camera_info.width) / static_cast<double>(param.width);
  double scale_y = static_cast<double>(camera_info.height) / static_cast<double>(param.height);

  camera_info.distortion_model = param.distortion_model;

  for (size_t j = 0; j < param.distortion_params.size(); j++) {
    camera_info.d.push_back(param.distortion_params[j]);
  }

  camera_info.k[0] = param.camera_matrix[0] * scale_x;
  camera_info.k[2] = camera_info.width / 2;
  camera_info.k[4] = param.camera_matrix[4] * scale_y;
  camera_info.k[5] = camera_info.height / 2;
  camera_info.k[8] = 1.0;

  camera_info.p[0] = param.projection_matrix[0] * scale_x;
  camera_info.p[2] = camera_info.width / 2;
  camera_info.p[5] = param.projection_matrix[5] * scale_y;
  camera_info.p[6] = camera_info.height / 2;
  camera_info.p[10] = 1.0;

  camera_info.r[0] = 1.0;
  camera_info.r[4] = 1.0;
  camera_info.r[8] = 1.0;

  return true;
}

bool ConfigureParser::load_camera_info_param(std::string & path,
    qrb_camera::CameraIntrinsicParam & param)
{
  RCLCPP_INFO(node_handler_->get_logger(), "load camera intrinsic param");

  if (path.empty()) {
    RCLCPP_ERROR(node_handler_->get_logger(), "camera_info_path is empty");
    return false;
  }

  YAML::Node node;
  try {
    node = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(node_handler_->get_logger(), "failed to load camera info yaml '%s': %s",
        path.c_str(), e.what());
    return false;
  }

  if (node.IsNull()) {
    RCLCPP_ERROR(node_handler_->get_logger(), "load camera intrinsic param failed");
    return false;
  }

  param.height = node["image_height"].as<uint32_t>();
  param.width = node["image_width"].as<uint32_t>();

  param.distortion_model = node["distortion_model"].as<std::string>();

  const YAML::Node & distortion = node["distortion_coefficients"]["data"];
  if (distortion.IsSequence()) {
    for (std::size_t i = 0; i < distortion.size(); ++i) {
      param.distortion_params.push_back(distortion[i].as<double>());
    }
  }

  const YAML::Node & camera_matrix = node["camera_matrix"]["data"];
  if (camera_matrix.IsSequence() && camera_matrix.size() == 9) {
    for (std::size_t i = 0; i < 9; ++i) {
      param.camera_matrix[i] = camera_matrix[i].as<double>();
    }
  }

  const YAML::Node & projection_matrix = node["projection_matrix"]["data"];
  if (projection_matrix.IsSequence() && projection_matrix.size() == 12) {
    for (std::size_t i = 0; i < 12; ++i) {
      param.projection_matrix[i] = projection_matrix[i].as<double>();
    }
  }

  return true;
}

uint32_t ConfigureParser::get_camera_id()
{
  return camera_.camera_id;
}

}  // namespace camera
}  // namespace qrb_ros
