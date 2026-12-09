// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#ifndef QRB_ROS_CAMERA__FRAME_CONVERSION_HPP_
#define QRB_ROS_CAMERA__FRAME_CONVERSION_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "camera_interface/camera_types.hpp"
#include "qrb_ros_transport_image_type/image.hpp"
#include "qrb_ros_transport_point_cloud2_type/point_cloud2.hpp"

namespace qrb_ros::camera
{
std::unique_ptr<transport::type::Image> make_image(const qrb_camera::CameraFrame & frame,
    const std::string & frame_id,
    int64_t time_offset);
sensor_msgs::msg::CameraInfo make_camera_info(const qrb_camera::CameraIntrinsicParam & intrinsic);
std_msgs::msg::Header make_data_header(const qrb_camera::CameraDataStamp & stamp,
    const std::string & frame_id,
    int64_t time_offset);
sensor_msgs::msg::Imu make_motion(const qrb_camera::CameraMotion & frame,
    const std::string & frame_id,
    int64_t time_offset);
geometry_msgs::msg::PoseStamped make_pose(const qrb_camera::CameraPose & frame,
    const std::string & frame_id,
    int64_t time_offset);
std_msgs::msg::String make_metadata(const qrb_camera::CameraMetadata & metadata);
geometry_msgs::msg::TransformStamped make_calibration_transform(
    const qrb_camera::CameraCalibration & calibration,
    const std::string & parent_frame,
    const std::string & child_frame);
std::unique_ptr<transport::type::PointCloud2> make_pointcloud(
    const qrb_camera::CameraPointCloud & frame,
    const std::string & frame_id,
    int64_t time_offset);
}  // namespace qrb_ros::camera
#endif
