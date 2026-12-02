// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "qrb_ros_camera/frame_conversion.hpp"

#include <algorithm>
#include <climits>
#include <iterator>
#include <stdexcept>

namespace qrb_ros::camera
{
std::unique_ptr<transport::type::Image> make_image(const qrb_camera::CameraFrame & frame,
    const std::string & frame_id,
    int64_t time_offset)
{
  if (frame.fd < 0 || frame.size == 0 || frame.size > INT_MAX || frame.width == 0 ||
      frame.height == 0 || frame.width > INT_MAX || frame.height > INT_MAX) {
    throw std::invalid_argument("invalid camera frame buffer/dimensions");
  }
  if ((time_offset > 0 && frame.timestamp > INT64_MAX - time_offset) ||
      (time_offset < 0 && frame.timestamp < INT64_MIN - time_offset)) {
    throw std::invalid_argument("camera timestamp overflow");
  }
  const int64_t stamp = frame.timestamp + time_offset;
  if (stamp < 0 || stamp / 1000000000LL > INT32_MAX) {
    throw std::invalid_argument("camera timestamp outside ROS range");
  }
  auto message = std::make_unique<transport::type::Image>();
  message->header.stamp.sec = static_cast<int32_t>(stamp / 1000000000LL);
  message->header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000LL);
  message->header.frame_id = frame_id;
  message->width = frame.width;
  message->height = frame.height;
  message->encoding = frame.format;
  // The fd is borrowed from the pool. Drop the wrapper mapping before returning the lease.
  message->dmabuf = std::shared_ptr<lib_mem_dmabuf::DmaBuffer>(
      new lib_mem_dmabuf::DmaBuffer(frame.fd, frame.size),
      [owner = frame.buffer_owner](lib_mem_dmabuf::DmaBuffer * buffer) mutable {
        buffer->unmap();
        delete buffer;
        owner.reset();
      });
  message->dmabuf->set_auto_release(false);
  return message;
}

sensor_msgs::msg::CameraInfo make_camera_info(const qrb_camera::CameraIntrinsicParam & intrinsic)
{
  if (!intrinsic.width || !intrinsic.height) {
    throw std::invalid_argument("invalid camera intrinsic dimensions");
  }
  sensor_msgs::msg::CameraInfo result;
  result.width = intrinsic.width;
  result.height = intrinsic.height;
  result.distortion_model = intrinsic.distortion_model;
  result.d = intrinsic.distortion_params;
  std::copy(
      std::begin(intrinsic.camera_matrix), std::end(intrinsic.camera_matrix), result.k.begin());
  std::copy(std::begin(intrinsic.projection_matrix), std::end(intrinsic.projection_matrix),
      result.p.begin());
  result.r[0] = result.r[4] = result.r[8] = 1.0;
  return result;
}
}  // namespace qrb_ros::camera
