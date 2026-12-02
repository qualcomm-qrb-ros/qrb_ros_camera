/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef QRB_ROS_CAMERA__CAMERA_NODE_HPP_
#define QRB_ROS_CAMERA__CAMERA_NODE_HPP_

#include <yaml-cpp/yaml.h>

#include <atomic>
#include <geometry_msgs/msg/accel_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <map>
#include <memory>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <vector>

#include "qrb_camera/camera_manager.hpp"
#include "qrb_ros_camera/configure_parser.hpp"
#include "qrb_ros_transport_image_type/image.hpp"
#include "qrb_ros_transport_point_cloud2_type/point_cloud2.hpp"
#include "rclcpp/rclcpp.hpp"

#define IMAGE_TOPIC_TYPE qrb_ros::transport::type::Image
#define CAMERA_INFO_TOPIC_TYPE sensor_msgs::msg::CameraInfo

namespace qrb_ros
{
namespace camera
{
struct StreamTimeStamp
{
  std::string stream_name;
  uint64_t timestamp = 0;
  int64_t frame_count = 0;
  int64_t latency = 0;
};

// Publishes the frames of one camera. Knows no camera backend implementation:
// CameraManager loads them through plugin_discovery and the `camera_backend` parameter
// (empty: the configured default; `camera_type` is a deprecated alias) picks one. When the
// opened backend is "realsense" the node additionally publishes the RealSense data
// (depth scale, motion, pose, metadata, device info/extrinsics, point cloud, derived
// images). Any failure while constructing throws, so a component container reports it
// instead of keeping a node that never publishes.
class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(const rclcpp::NodeOptions & options);
  ~CameraNode() override;

private:
  void open_camera();
  void init_publishers();
  void init_realsense_publishers(int queue_depth);
  void start_camera();
  void calculate_offset();

  void publish_image(std::unique_ptr<qrb_camera::CameraFrame> frame);
  void publish_color_image(int stream_index, std::unique_ptr<qrb_camera::CameraFrame> frame);
  void publish_realsense_image(int stream_index, std::unique_ptr<qrb_camera::CameraFrame> frame);

  void show_fps(const std::string & name,
      const std::string & format,
      int64_t & latency,
      uint64_t & last_record_timestamp,
      uint64_t current_frame_timestamp,
      int64_t & frame_count,
      int height,
      int width,
      int stride,
      int slice,
      int frame_id);

  std::unique_ptr<qrb_ros::transport::type::Image> convert_camera_frame_to_msg(
      std::unique_ptr<qrb_camera::CameraFrame> frame);

  void publish_motion(const qrb_camera::CameraMotion & frame);
  void publish_pose(const qrb_camera::CameraPose & frame);
  void publish_metadata(const qrb_camera::CameraMetadata & metadata);
  void publish_device_info(const qrb_camera::CameraDeviceInfo & info);
  void publish_pointcloud(const qrb_camera::CameraPointCloud & frame);
  void publish_derived(const qrb_camera::CameraFrame & frame);
  int64_t data_time_offset(const qrb_camera::CameraDataStamp & stamp);
  std::string data_frame_id(const std::string & stream, bool optical = true) const;

  std::vector<std::shared_ptr<rclcpp::Publisher<IMAGE_TOPIC_TYPE>>> color_image_pub_vector_;
  std::vector<std::shared_ptr<rclcpp::Publisher<CAMERA_INFO_TOPIC_TYPE>>>
      color_camera_info_pub_vector_;

  std::shared_ptr<qrb_ros::camera::ConfigureParser> configure_;

  int camera_index_ = -1;
  // True when the opened backend is RealSense: its frames are owned (DMA pool leases), its
  // timestamps are already in the system epoch (now_ns()), and it has the extra data streams.
  bool realsense_ = false;
  // ROS time minus the camera's clock (ICameraDevice::now_ns()); added to frame timestamps.
  // Recomputed every second (offset_timer_): the two clocks drift apart when the system
  // clock is slewed or stepped by time synchronization (NTP / gPTP), while e.g. the QTimer
  // is a free-running hardware counter. Written by the timer, read by the frame callbacks.
  // RealSense: 0 for wall time (timestamps already in the system epoch), no timer; with
  // use_sim_time the arrival time is mapped to ROS time per message.
  std::atomic<int64_t> time_offset_{0};
  bool time_offset_valid_ = false;
  rclcpp::TimerBase::SharedPtr offset_timer_;

  std::vector<StreamTimeStamp> stream_ts_;
  std::vector<CAMERA_INFO_TOPIC_TYPE> camera_infos_;

  // RealSense only.
  std::vector<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> depth_scale_publishers_;
  std::vector<double> depth_scales_;
  rclcpp::Publisher<transport::type::PointCloud2>::SharedPtr pointcloud_publisher_;
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr> motion_publishers_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr acceleration_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pose_details_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr metadata_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr device_info_publisher_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::map<std::string, rclcpp::Publisher<IMAGE_TOPIC_TYPE>::SharedPtr> derived_publishers_;
  std::map<std::string, rclcpp::Publisher<CAMERA_INFO_TOPIC_TYPE>::SharedPtr>
      derived_info_publishers_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr>
      derived_scale_publishers_;

  // Created after the selection parameters are parsed (camera_backend decides what it
  // loads), before the backend-specific stream parameters. Declared last, so it is
  // destroyed first: the camera stops and the backend unloads before the publishers it
  // calls back into go away.
  std::unique_ptr<qrb_camera::CameraManager> manager_;
};
}  // namespace camera
}  // namespace qrb_ros
#endif  // QRB_ROS_CAMERA__CAMERA_NODE_HPP_
