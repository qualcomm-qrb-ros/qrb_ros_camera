/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef QRB_ROS_CAMERA__CONFIGURE_PARSER_HPP_
#define QRB_ROS_CAMERA__CONFIGURE_PARSER_HPP_

#include <yaml-cpp/yaml.h>

#include <sensor_msgs/msg/camera_info.hpp>
#include <string>
#include <vector>

#include "camera_interface/camera_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qrb_ros
{
namespace camera
{
// Name of the RealSense camera backend plugin (plugin_discovery BACKEND). The node only
// uses it to pick the RealSense stream/publisher rules; the backend itself is a plugin.
inline constexpr const char * kRealSenseBackend = "realsense";

// Reads the node parameters in two phases:
//   1. init_selection(): camera_backend (or the deprecated camera_type alias), camera_id and
//      serial_number, i.e. everything needed to construct the CameraManager and open a camera;
//   2. init_streams(backend): the stream configuration of the backend actually opened
//      (RealSense profiles/options, or the upstream nv12 streams + camera_info YAML).
// init() runs both phases for direct users: phase 2 uses the explicitly selected backend, or
// the legacy (non-RealSense) rules if none is selected.
class ConfigureParser
{
public:
  explicit ConfigureParser(rclcpp::Node * node_handler);

  bool init();

  bool init_selection();
  bool init_streams(const std::string & backend);

  uint32_t get_camera_id();

  // Applies the camera_id default for the canonical `backend` name when camera_id was not
  // set: 0 (the first listed device) for RealSense, an error for every other backend.
  // CameraNode calls it with the backend the CameraManager resolved before using camera_id;
  // init_streams() calls it with the backend actually used.
  bool resolve_camera_id(const std::string & backend);

  // The requested backend: camera_backend trimmed, spelling preserved (plugin names are
  // case-sensitive), or the lower-cased camera_type alias; empty: the configured default.
  const std::string & get_camera_backend() const { return camera_backend_; }

  // serial_number parameter: device id that overrides camera_id as camera selector.
  const std::string & get_serial_number() const { return camera_.serial_number; }

  // True after init_streams() selected the RealSense rules.
  bool is_realsense() const { return realsense_; }

  qrb_camera::CameraConfigure & get_camera_param();

  bool get_camera_info(const uint32_t width,
      const uint32_t height,
      sensor_msgs::msg::CameraInfo & camera_info);

private:
  bool load_camera_info_param(std::string & path, qrb_camera::CameraIntrinsicParam & param);
  void parse_realsense_streams();
  bool parse_default_streams();

  bool selected_{false};
  bool init_{false};
  bool realsense_{false};
  bool camera_id_set_{false};  // camera_id given as parameter (override)
  std::string camera_backend_;
  qrb_camera::CameraConfigure camera_;
  rclcpp::Node * node_handler_;
};
}  // namespace camera
}  // namespace qrb_ros
#endif  // QRB_ROS_CAMERA__CONFIGURE_PARSER_HPP_
