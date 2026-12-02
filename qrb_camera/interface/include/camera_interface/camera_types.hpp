/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// Plain data types of the camera domain, shared by the backends, qrb_camera and its
// consumers (for example qrb_ros_camera). No vendor SDK, no ROS.

#ifndef CAMERA_INTERFACE__CAMERA_TYPES_HPP_
#define CAMERA_INTERFACE__CAMERA_TYPES_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace qrb_camera
{
enum class StreamType : uint32_t
{
  Track,
  Snapshot,
};

struct RealSenseOptions
{
  bool enable_accel{false};
  bool enable_gyro{false};
  bool enable_pose{false};
  uint32_t accel_fps{0};
  uint32_t gyro_fps{0};
  uint32_t pose_fps{0};
  bool publish_metadata{true};
  bool enable_pointcloud{false};
  bool pointcloud_color{false};
  uint32_t pointcloud_every_n{1};
  uint32_t pointcloud_buffer_count{4};
  std::string pointcloud_depth_stream{"depth"};
  std::string pointcloud_color_stream{"color"};
  std::string align_to;  // Empty, depth, or color; original images remain unchanged.
  bool depth_spatial_filter{false};
  bool depth_temporal_filter{false};
  bool depth_hole_filling{false};
};

struct CameraDataStamp
{
  std::string stream_name;
  uint64_t frame_number{0};
  int64_t timestamp{0};
  int64_t arrival_timestamp{0};
  std::string timestamp_domain;
};

struct CameraMetadata
{
  CameraDataStamp stamp;
  std::vector<std::pair<std::string, int64_t>> values;
};

struct CameraMotion
{
  CameraDataStamp stamp;
  std::string source;  // accel (m/s^2) or gyro (rad/s), sensor coordinates.
  double xyz[3]{};
};

struct CameraPose
{
  CameraDataStamp stamp;
  double translation[3]{};
  double rotation[4]{};  // x, y, z, w
  double velocity[3]{};
  double angular_velocity[3]{};
  double acceleration[3]{};
  double angular_acceleration[3]{};
  uint32_t tracker_confidence{0};
  uint32_t mapper_confidence{0};
};

struct CameraCalibration
{
  std::string from_stream;
  std::string to_stream;
  double rotation[9]{};     // SDK column-major, p_to = R * p_from + translation.
  double translation[3]{};  // metres
};

struct CameraDeviceInfo
{
  std::string capabilities_json;
  std::vector<CameraCalibration> extrinsics;
};

struct CameraPointCloud
{
  CameraDataStamp stamp;
  uint32_t width{0};
  uint32_t height{0};
  uint32_t point_step{0};
  uint32_t row_step{0};
  bool colored{false};
  int fd{-1};
  uint64_t size{0};
  std::shared_ptr<void> buffer_owner;
};

struct CameraDataCallbacks
{
  std::function<void(const CameraMotion &)> motion;
  std::function<void(const CameraPose &)> pose;
  std::function<void(const CameraMetadata &)> metadata;
  std::function<void(const CameraDeviceInfo &)> device_info;
  std::function<void(const CameraPointCloud &)> pointcloud;
  std::function<void()> error;
};

struct CameraIntrinsicParam;

// One frame as handed to the consumer's ImageCallback.
// Without buffer_owner, data/fd are only valid during the callback (QCarCam).
// An owned frame retains its pool slot until the last shared owner is released.
// Retaining only the raw address or fd does not retain that lease.
struct CameraFrame
{
  std::string stream_name;
  uint32_t frame_id = 0;
  uint64_t size = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t slice = 0;
  std::string format;
  int64_t timestamp = 0;  // ns, in the clock of ICameraDevice::now_ns()
  int32_t fd = -1;
  uint8_t * data = nullptr;
  int32_t orientation = 0;
  std::shared_ptr<void> buffer_owner;
  std::shared_ptr<const CameraIntrinsicParam> intrinsics;
  int64_t arrival_timestamp{0};
  std::string timestamp_domain;
  double depth_scale{0.0};
  std::string coordinate_stream;  // Empty uses stream_name; aligned images use the target stream.
};

using ImageCallback = std::function<void(std::unique_ptr<CameraFrame> frame)>;

struct StreamParam
{
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t frame_rate = 0;
  std::string format;
  int32_t orientation = 0;
  std::string name;
  std::string source;
};

struct CameraParam
{
  std::string serial_number;
  std::string dma_heap{"/dev/dma_heap/system"};
  uint32_t buffer_count{8};
  std::vector<StreamParam> track_params;
  std::vector<StreamParam> snapshot_params;
  std::vector<StreamParam> video_params;
  RealSenseOptions realsense;
};

struct CameraIntrinsicParam
{
  uint32_t width = 0;
  uint32_t height = 0;
  std::string distortion_model;
  std::vector<double> distortion_params;
  double camera_matrix[9] = {};
  double projection_matrix[12] = {};
};

struct CameraExtrinsicParam
{
  double rotation[9] = {};
  double translation[3] = {};
};

struct CameraConfigure
{
  int camera_id = -1;
  std::string camera_type;
  int stream_size = 0;

  std::string serial_number;
  std::string dma_heap{"/dev/dma_heap/system"};
  uint32_t buffer_count{8};
  std::vector<std::string> stream_sources;
  std::vector<std::string> stream_names;
  std::vector<std::string> stream_formats;
  std::vector<uint32_t> stream_widths;
  std::vector<uint32_t> stream_heights;
  std::vector<uint32_t> stream_fps;
  std::vector<StreamType> stream_type;

  std::vector<CameraIntrinsicParam> camera_intrinsic_params;
  CameraExtrinsicParam camera_extrinsic_param;
  RealSenseOptions realsense;
};
}  // namespace qrb_camera

#endif  // CAMERA_INTERFACE__CAMERA_TYPES_HPP_
