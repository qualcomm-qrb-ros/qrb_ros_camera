// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "qrb_camera/realsense_support.hpp"
#include "qrb_ros_camera/camera_node.hpp"
#include "qrb_ros_camera/frame_conversion.hpp"

namespace qrb_ros::camera
{
std::string CameraNode::data_frame_id(const std::string & stream, bool optical) const
{
  return "cam" + std::to_string(configure_->get_camera_param().camera_id) + "_" + stream +
         (optical ? "_optical_frame" : "_frame");
}

int64_t CameraNode::data_time_offset(const qrb_camera::CameraDataStamp & stamp)
{
  return get_clock()->ros_time_is_active() ? now().nanoseconds() - stamp.arrival_timestamp : 0;
}

void CameraNode::init_realsense_publishers(int queue_depth)
{
  const auto & config = configure_->get_camera_param();
  const auto & options = config.realsense;
  const std::string prefix = "cam" + std::to_string(config.camera_id) + "_";
  rclcpp::PublisherOptions ipc, latched;
  ipc.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  device_info_publisher_ = create_publisher<std_msgs::msg::String>(
      prefix + "device_info", rclcpp::QoS(1).reliable().transient_local(), latched);
  static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(
      this, tf2_ros::StaticBroadcasterQoS(), latched);
  if (options.publish_metadata) {
    metadata_publisher_ =
        create_publisher<std_msgs::msg::String>(prefix + "metadata", queue_depth, ipc);
  }
  if (options.enable_accel) {
    motion_publishers_["accel"] = create_publisher<sensor_msgs::msg::Imu>(
        prefix + "accel", rclcpp::QoS(64).best_effort(), ipc);
  }
  if (options.enable_gyro) {
    motion_publishers_["gyro"] = create_publisher<sensor_msgs::msg::Imu>(
        prefix + "gyro", rclcpp::QoS(64).best_effort(), ipc);
  }
  if (options.enable_pose) {
    pose_publisher_ =
        create_publisher<geometry_msgs::msg::PoseStamped>(prefix + "pose", queue_depth, ipc);
    velocity_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        prefix + "pose_velocity", queue_depth, ipc);
    acceleration_publisher_ = create_publisher<geometry_msgs::msg::AccelStamped>(
        prefix + "pose_acceleration", queue_depth, ipc);
    pose_details_publisher_ =
        create_publisher<std_msgs::msg::String>(prefix + "pose_details", queue_depth, ipc);
  }
  if (options.enable_pointcloud) {
    const auto depth =
        std::min(static_cast<uint32_t>(queue_depth), options.pointcloud_buffer_count);
    pointcloud_publisher_ =
        create_publisher<transport::type::PointCloud2>(prefix + "points", depth, ipc);
  }
  auto derived = [&](const std::string & name, bool is_depth) {
    if (std::find(config.stream_names.begin(), config.stream_names.end(), name) !=
        config.stream_names.end()) {
      throw std::invalid_argument("derived output name conflicts with raw stream: " + name);
    }
    derived_publishers_[name] = create_publisher<IMAGE_TOPIC_TYPE>(prefix + name, queue_depth, ipc);
    derived_info_publishers_[name] =
        create_publisher<CAMERA_INFO_TOPIC_TYPE>(prefix + name + "_camera_info", queue_depth, ipc);
    if (is_depth) {
      derived_scale_publishers_[name] = create_publisher<std_msgs::msg::Float64>(
          prefix + name + "_depth_scale", rclcpp::QoS(1).reliable().transient_local(), latched);
    }
  };
  for (int i = 0; i < config.stream_size; ++i) {
    const auto & source = config.stream_sources[i];
    if (source == "depth" && (options.depth_spatial_filter || options.depth_temporal_filter ||
                                 options.depth_hole_filling)) {
      derived(config.stream_names[i] + "_filtered", true);
    }
    if (!options.align_to.empty() && ((source == "depth" && options.align_to == "color") ||
                                         (source == "color" && options.align_to == "depth"))) {
      derived(config.stream_names[i] + "_aligned_to_" + options.align_to, source == "depth");
    }
  }
}

void CameraNode::publish_motion(const qrb_camera::CameraMotion & frame)
{
  auto found = motion_publishers_.find(frame.source);
  if (found == motion_publishers_.end()) {
    return;
  }
  found->second->publish(make_motion(
      frame, data_frame_id(frame.stamp.stream_name, false), data_time_offset(frame.stamp)));
}

void CameraNode::publish_pose(const qrb_camera::CameraPose & frame)
{
  if (!pose_publisher_) {
    return;
  }
  const auto pose =
      make_pose(frame, data_frame_id("pose_world", false), data_time_offset(frame.stamp));
  geometry_msgs::msg::TwistStamped velocity;
  geometry_msgs::msg::AccelStamped acceleration;
  velocity.header = acceleration.header = pose.header;
  auto vector = [](const double (&source)[3], geometry_msgs::msg::Vector3 & target) {
    for (auto value : source) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("nonfinite pose derivatives");
      }
    }
    target.x = source[0];
    target.y = source[1];
    target.z = source[2];
  };
  vector(frame.velocity, velocity.twist.linear);
  vector(frame.angular_velocity, velocity.twist.angular);
  vector(frame.acceleration, acceleration.accel.linear);
  vector(frame.angular_acceleration, acceleration.accel.angular);
  std::ostringstream details;
  details << "{\"frame_number\":" << frame.stamp.frame_number
          << ",\"timestamp_ns\":" << frame.stamp.timestamp << ",\"timestamp_domain\":" << '"'
          << qrb_camera::realsense::json_escape(frame.stamp.timestamp_domain) << '"'
          << ",\"tracker_confidence\":" << frame.tracker_confidence
          << ",\"mapper_confidence\":" << frame.mapper_confidence << '}';
  std_msgs::msg::String message;
  message.data = details.str();
  pose_publisher_->publish(pose);
  velocity_publisher_->publish(velocity);
  acceleration_publisher_->publish(acceleration);
  pose_details_publisher_->publish(message);
}

void CameraNode::publish_metadata(const qrb_camera::CameraMetadata & metadata)
{
  if (metadata_publisher_) {
    metadata_publisher_->publish(make_metadata(metadata));
  }
}

void CameraNode::publish_device_info(const qrb_camera::CameraDeviceInfo & info)
{
  std_msgs::msg::String message;
  message.data = info.capabilities_json;
  device_info_publisher_->publish(message);
  const auto & config = configure_->get_camera_param();
  std::string reference;
  for (int i = 0; i < config.stream_size; ++i) {
    if (reference.empty() || config.stream_sources[i] == "depth") {
      reference = config.stream_names[i];
    }
    if (config.stream_sources[i] == "depth") {
      break;
    }
  }
  if (reference.empty()) {
    reference = config.realsense.enable_accel ? "accel" :
                config.realsense.enable_gyro  ? "gyro" :
                                                "pose";
  }
  auto optical = [&](const std::string & name) {
    return std::find(config.stream_names.begin(), config.stream_names.end(), name) !=
           config.stream_names.end();
  };
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  for (const auto & extrinsic : info.extrinsics) {
    if (extrinsic.to_stream != reference || extrinsic.from_stream == reference) {
      continue;
    }
    auto transform =
        make_calibration_transform(extrinsic, data_frame_id(reference, optical(reference)),
            data_frame_id(extrinsic.from_stream, optical(extrinsic.from_stream)));
    transform.header.stamp = now();
    transforms.push_back(transform);
  }
  if (!transforms.empty()) {
    static_tf_->sendTransform(transforms);
  }
}

void CameraNode::publish_pointcloud(const qrb_camera::CameraPointCloud & frame)
{
  if (pointcloud_publisher_) {
    pointcloud_publisher_->publish(make_pointcloud(
        frame, data_frame_id(frame.stamp.stream_name), data_time_offset(frame.stamp)));
  }
}

void CameraNode::publish_derived(const qrb_camera::CameraFrame & frame)
{
  try {
    if (!frame.buffer_owner) {
      throw std::invalid_argument("derived image has no lease");
    }
    auto message = convert_camera_frame_to_msg(std::make_unique<qrb_camera::CameraFrame>(frame));
    if (frame.intrinsics) {
      if (frame.intrinsics->width != frame.width || frame.intrinsics->height != frame.height) {
        throw std::invalid_argument("derived image intrinsics mismatch");
      }
      auto info = make_camera_info(*frame.intrinsics);
      info.header = message->header;
      derived_info_publishers_.at(frame.stream_name)->publish(info);
    }
    if (auto scale = derived_scale_publishers_.find(frame.stream_name);
        scale != derived_scale_publishers_.end()) {
      if (!std::isfinite(frame.depth_scale) || frame.depth_scale <= 0) {
        throw std::invalid_argument("invalid derived depth scale");
      }
      std_msgs::msg::Float64 value;
      value.data = frame.depth_scale;
      scale->second->publish(value);
    }
    derived_publishers_.at(frame.stream_name)->publish(std::move(message));
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "derived publish: %s", error.what());
  }
}
}  // namespace qrb_ros::camera
