// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <climits>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "qrb_camera/realsense_support.hpp"
#include "qrb_ros_camera/frame_conversion.hpp"

namespace qrb_ros::camera
{
std_msgs::msg::Header make_data_header(const qrb_camera::CameraDataStamp & stamp,
    const std::string & frame_id,
    int64_t time_offset)
{
  if ((time_offset > 0 && stamp.timestamp > INT64_MAX - time_offset) ||
      (time_offset < 0 && stamp.timestamp < INT64_MIN - time_offset)) {
    throw std::invalid_argument("data timestamp overflow");
  }
  const auto time = stamp.timestamp + time_offset;
  if (time < 0 || time / 1000000000LL > INT32_MAX) {
    throw std::invalid_argument("data timestamp outside ROS range");
  }
  std_msgs::msg::Header header;
  header.frame_id = frame_id;
  header.stamp.sec = static_cast<int32_t>(time / 1000000000LL);
  header.stamp.nanosec = static_cast<uint32_t>(time % 1000000000LL);
  return header;
}

sensor_msgs::msg::Imu make_motion(const qrb_camera::CameraMotion & frame,
    const std::string & frame_id,
    int64_t time_offset)
{
  sensor_msgs::msg::Imu result;
  result.header = make_data_header(frame.stamp, frame_id, time_offset);
  for (auto value : frame.xyz) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("nonfinite motion sample");
    }
  }
  result.orientation_covariance[0] = -1;
  result.angular_velocity_covariance[0] = -1;
  result.linear_acceleration_covariance[0] = -1;
  if (frame.source == "accel") {
    result.linear_acceleration.x = frame.xyz[0];
    result.linear_acceleration.y = frame.xyz[1];
    result.linear_acceleration.z = frame.xyz[2];
    result.linear_acceleration_covariance[0] = 0;  // Present, covariance unknown.
  } else if (frame.source == "gyro") {
    result.angular_velocity.x = frame.xyz[0];
    result.angular_velocity.y = frame.xyz[1];
    result.angular_velocity.z = frame.xyz[2];
    result.angular_velocity_covariance[0] = 0;
  } else {
    throw std::invalid_argument("motion source must be accel or gyro");
  }
  return result;
}

geometry_msgs::msg::PoseStamped make_pose(const qrb_camera::CameraPose & frame,
    const std::string & frame_id,
    int64_t time_offset)
{
  geometry_msgs::msg::PoseStamped result;
  result.header = make_data_header(frame.stamp, frame_id, time_offset);
  for (auto value : frame.translation) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("nonfinite pose translation");
    }
  }
  double norm = 0;
  for (auto value : frame.rotation) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("nonfinite pose rotation");
    }
    norm += value * value;
  }
  if (norm < 1e-12 || std::abs(norm - 1.0) > 0.01) {
    throw std::invalid_argument("invalid pose quaternion");
  }
  result.pose.position.x = frame.translation[0];
  result.pose.position.y = frame.translation[1];
  result.pose.position.z = frame.translation[2];
  result.pose.orientation.x = frame.rotation[0];
  result.pose.orientation.y = frame.rotation[1];
  result.pose.orientation.z = frame.rotation[2];
  result.pose.orientation.w = frame.rotation[3];
  return result;
}

std_msgs::msg::String make_metadata(const qrb_camera::CameraMetadata & metadata)
{
  const auto quote = [](const std::string & value) {
    return '"' + qrb_camera::realsense::json_escape(value) + '"';
  };
  std::ostringstream json;
  json.imbue(std::locale::classic());
  json << "{\"stream\":" << quote(metadata.stamp.stream_name)
       << ",\"frame_number\":" << metadata.stamp.frame_number
       << ",\"timestamp_ns\":" << metadata.stamp.timestamp
       << ",\"arrival_timestamp_ns\":" << metadata.stamp.arrival_timestamp
       << ",\"timestamp_domain\":" << quote(metadata.stamp.timestamp_domain) << ",\"values\":{";
  bool first = true;
  for (const auto & value : metadata.values) {
    if (!first) {
      json << ',';
    }
    first = false;
    json << quote(value.first) << ':' << value.second;
  }
  json << "}}";
  std_msgs::msg::String result;
  result.data = json.str();
  return result;
}

geometry_msgs::msg::TransformStamped make_calibration_transform(
    const qrb_camera::CameraCalibration & calibration,
    const std::string & parent_frame,
    const std::string & child_frame)
{
  for (auto value : calibration.rotation) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("nonfinite calibration rotation");
    }
  }
  for (auto value : calibration.translation) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("nonfinite calibration translation");
    }
  }
  const auto & r = calibration.rotation;
  // SDK is column-major and maps child coordinates into the parent: p_parent = R*p_child+t.
  tf2::Matrix3x3 matrix(r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]);
  if (std::abs(matrix.determinant() - 1.0) > 0.01) {
    throw std::invalid_argument("invalid calibration rotation determinant");
  }
  const auto identity = matrix.transpose() * matrix;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      if (std::abs(identity[i][j] - (i == j ? 1.0 : 0.0)) > 0.01) {
        throw std::invalid_argument("nonorthogonal calibration rotation");
      }
    }
  }
  tf2::Quaternion quaternion;
  matrix.getRotation(quaternion);
  quaternion.normalize();
  geometry_msgs::msg::TransformStamped result;
  result.header.frame_id = parent_frame;
  result.child_frame_id = child_frame;
  result.transform.translation.x = calibration.translation[0];
  result.transform.translation.y = calibration.translation[1];
  result.transform.translation.z = calibration.translation[2];
  result.transform.rotation.x = quaternion.x();
  result.transform.rotation.y = quaternion.y();
  result.transform.rotation.z = quaternion.z();
  result.transform.rotation.w = quaternion.w();
  return result;
}

std::unique_ptr<transport::type::PointCloud2> make_pointcloud(
    const qrb_camera::CameraPointCloud & frame,
    const std::string & frame_id,
    int64_t time_offset)
{
  const uint64_t row_min = static_cast<uint64_t>(frame.width) * frame.point_step;
  const uint64_t bytes = static_cast<uint64_t>(frame.row_step) * frame.height;
  if (!frame.width || !frame.height || frame.point_step != (frame.colored ? 16u : 12u) ||
      frame.row_step < row_min || !bytes || frame.size < bytes || frame.size > INT_MAX ||
      frame.fd < 0 || !frame.buffer_owner) {
    throw std::invalid_argument("invalid owned pointcloud layout");
  }
  auto result = std::make_unique<transport::type::PointCloud2>();
  result->header = make_data_header(frame.stamp, frame_id, time_offset);
  result->width = frame.width;
  result->height = frame.height;
  result->point_step = frame.point_step;
  result->row_step = frame.row_step;
  result->is_bigendian = false;
  result->is_dense = false;
  const char * names[] = {"x", "y", "z", "rgb"};
  for (uint32_t i = 0; i < (frame.colored ? 4u : 3u); ++i) {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = i * 4;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    result->fields.push_back(field);
  }
  result->data_fd =
      std::shared_ptr<lib_mem_dmabuf::DmaBuffer>(new lib_mem_dmabuf::DmaBuffer(frame.fd, bytes),
          [owner = frame.buffer_owner](lib_mem_dmabuf::DmaBuffer * buffer) mutable {
            buffer->unmap();
            delete buffer;
            owner.reset();
          });
  result->data_fd->set_auto_release(false);
  return result;
}
}  // namespace qrb_ros::camera
