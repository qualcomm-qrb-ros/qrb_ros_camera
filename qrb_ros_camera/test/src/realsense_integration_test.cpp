// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <fcntl.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>

#include "qrb_camera/dma_buffer_pool.hpp"
#include "qrb_ros_camera/configure_parser.hpp"
#include "qrb_ros_camera/frame_conversion.hpp"

using namespace qrb_ros::camera;
using Image = qrb_ros::transport::type::Image;
void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}
template <class F>
void rejected(F f)
{
  try {
    f();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("invalid data accepted");
}
#ifndef QRB_ROS_CAMERA_CONFIG_DIR
#error "QRB_ROS_CAMERA_CONFIG_DIR must point to qrb_ros_camera/config"
#endif

// camera_backend selection, the deprecated camera_type alias and the two parser phases.
// SDK-free: no CameraManager, no backend plugin.
void check_backend_selection()
{
  using Parser = qrb_ros::camera::ConfigureParser;
  const std::string yaml = std::string(QRB_ROS_CAMERA_CONFIG_DIR) + "/camera_info_imx577.yaml";
  auto node = [](const std::vector<rclcpp::Parameter> & overrides) {
    return std::make_shared<rclcpp::Node>(
        "backend_selection", rclcpp::NodeOptions().parameter_overrides(overrides));
  };
  const std::vector<rclcpp::Parameter> streams{
      {"stream_size", 2}, {"stream_name", std::vector<std::string>{"color", "depth"}}};
  auto with = [&](std::vector<rclcpp::Parameter> extra) {
    auto all = streams;
    all.insert(all.end(), extra.begin(), extra.end());
    return all;
  };
  {
    auto n = node(with({{"camera_backend", " realsense "}, {"serial_number", "260422270068"}}));
    Parser parser(n.get());
    check(parser.init() && parser.is_realsense() && parser.get_camera_backend() == "realsense",
        "camera_backend realsense not selected (trim)");
    check(parser.get_serial_number() == "260422270068" && parser.get_camera_id() == 0,
        "RealSense serial/default camera_id mismatch");
    check(parser.get_camera_param().stream_formats == std::vector<std::string>{"rgb8", "16UC1"},
        "camera_backend realsense defaults mismatch");
  }
  {
    // Backend names are case-sensitive: the spelling is kept (the CameraManager's exact lookup
    // rejects "RealSense"); standalone it is not the RealSense backend, so camera_id is required.
    auto n = node(with({{"camera_backend", " RealSense "}}));
    Parser parser(n.get());
    check(!parser.init() && parser.get_camera_backend() == "RealSense",
        "camera_backend spelling not preserved / case-folded to RealSense");
  }
  {
    auto n = node({{"camera_backend", "My_Vendor"}});
    Parser parser(n.get());
    check(parser.init_selection() && parser.get_camera_backend() == "My_Vendor" &&
              !parser.resolve_camera_id("My_Vendor"),
        "non-RealSense backend without camera_id accepted");
  }
  {
    // An alias (the plugin name) the CameraManager resolves to "realsense": the parser keeps
    // the requested name and applies the RealSense rules/defaults for the canonical one.
    auto n = node(with({{"camera_backend", "camera/RealSenseCamera"}}));
    Parser parser(n.get());
    check(parser.init_selection() && parser.get_camera_backend() == "camera/RealSenseCamera",
        "plugin-name alias not kept");
    check(parser.resolve_camera_id("realsense") && parser.get_camera_id() == 0,
        "plugin-name alias: RealSense camera_id default");
    check(parser.init_streams("realsense") && parser.is_realsense() &&
              parser.get_camera_param().camera_type == "realsense" &&
              parser.get_camera_param().stream_formats == std::vector<std::string>{"rgb8", "16UC1"},
        "plugin-name alias resolved to realsense rejected");
  }
  {
    auto n = node(with({{"camera_type", "RealSense"}}));
    Parser parser(n.get());
    check(parser.init() && parser.is_realsense() && parser.get_camera_backend() == "realsense",
        "camera_type alias not case-insensitive");
  }
  {
    auto n = node(with({{"camera_backend", "realsense"}, {"camera_type", "realsense"}}));
    Parser parser(n.get());
    check(parser.init() && parser.is_realsense(), "matching camera_type alias rejected");
  }
  {
    auto n = node(with({{"camera_backend", "qcarcam"}, {"camera_type", "realsense"}}));
    Parser parser(n.get());
    check(!parser.init_selection(), "conflicting camera_type alias accepted");
  }
  {
    auto n = node(with({{"camera_backend", "qmmf"}, {"camera_type", "realsense"}}));
    Parser parser(n.get());
    check(!parser.init(), "conflicting camera_type/camera_backend accepted");
  }
  {
    // Legacy/default rules without a selected backend: camera_id and YAML are required.
    auto n = node({{"camera_id", 3}, {"stream_name", std::vector<std::string>{"stream1"}}});
    Parser parser(n.get());
    check(!parser.init(), "legacy config without camera_info_path accepted");
  }
  {
    auto n =
        node({{"stream_name", std::vector<std::string>{"stream1"}}, {"camera_info_path", yaml}});
    Parser parser(n.get());
    check(!parser.init(), "legacy config without camera_id accepted");
  }
  for (const auto & selection : std::vector<std::vector<rclcpp::Parameter>>{
           {}, {{"camera_backend", "My_Vendor"}}, {{"camera_type", "qcarcam"}}}) {
    auto params = selection;
    params.push_back({"camera_id", 3});
    params.push_back({"stream_name", std::vector<std::string>{"stream1"}});
    params.push_back({"camera_info_path", yaml});
    auto n = node(params);
    Parser parser(n.get());
    check(parser.init() && !parser.is_realsense(), "upstream stream config rejected");
    const auto & config = parser.get_camera_param();
    check(config.camera_type == parser.get_camera_backend(), "custom backend name changed");
    check(config.stream_formats == std::vector<std::string>{"nv12"} &&
              config.stream_widths[0] == 1920 && config.stream_heights[0] == 1080 &&
              config.camera_intrinsic_params.size() == 1 && config.camera_id == 3,
        "upstream stream defaults mismatch");
    sensor_msgs::msg::CameraInfo info;
    check(parser.get_camera_info(1920, 1080, info) && info.k[2] == 960 && info.k[5] == 540,
        "upstream camera_info mismatch");
  }
  {
    // The configured default backend turns out to be RealSense: phase 2 uses the RealSense
    // rules, without the legacy YAML or nv12 defaults.
    auto n = node(with({{"camera_id", 2}}));
    Parser parser(n.get());
    check(!parser.init_streams("realsense"), "streams parsed before selection");
    check(parser.init_selection() && parser.get_camera_backend().empty(), "default selection");
    check(
        parser.init_streams("realsense") && parser.is_realsense() && parser.get_camera_id() == 2 &&
            parser.get_camera_param().stream_formats == std::vector<std::string>{"rgb8", "16UC1"} &&
            parser.get_camera_param().camera_type == "realsense",
        "default-selected RealSense used legacy rules");
    check(!parser.init_streams("realsense"), "streams parsed twice");
  }
  for (const bool resolve_first : {true, false}) {
    // Default-selected RealSense without camera_id: camera_id 0, no YAML (CameraNode resolves
    // against default_backend() first; init_streams() alone resolves it too).
    auto n = node(streams);
    Parser parser(n.get());
    check(parser.init_selection() && parser.get_camera_backend().empty(), "default selection");
    check(!resolve_first || parser.resolve_camera_id("realsense"), "RealSense camera_id default");
    check(parser.init_streams("realsense") && parser.is_realsense() &&
              parser.get_camera_id() == 0 && parser.get_camera_param().camera_id == 0,
        "default-selected RealSense without camera_id rejected");
  }
  {
    auto n =
        node({{"stream_name", std::vector<std::string>{"stream1"}}, {"camera_info_path", yaml}});
    Parser parser(n.get());
    check(parser.init_selection() && !parser.resolve_camera_id("qmmf"),
        "default-selected non-RealSense backend without camera_id accepted");
  }
  {
    auto n = node(with({{"camera_id", -1}}));
    Parser parser(n.get());
    check(!parser.init_selection(), "explicit camera_id -1 accepted");
  }
}

void check_parser()
{
  auto parse = [](const std::vector<rclcpp::Parameter> & overrides) {
    auto node = std::make_shared<rclcpp::Node>(
        "config_validation", rclcpp::NodeOptions().parameter_overrides(overrides));
    qrb_ros::camera::ConfigureParser parser(node.get());
    return parser.init();
  };
  const std::vector<rclcpp::Parameter> base{{"camera_type", "realsense"}, {"stream_size", 2},
      {"stream_name", std::vector<std::string>{"color", "depth"}}};
  check(parse(base), "valid RealSense config rejected");
  auto invalid = [&](rclcpp::Parameter parameter) {
    auto overrides = base;
    overrides.erase(
        std::remove_if(overrides.begin(), overrides.end(),
            [&](const auto & value) { return value.get_name() == parameter.get_name(); }),
        overrides.end());
    overrides.push_back(std::move(parameter));
    check(!parse(overrides), "invalid RealSense config accepted");
  };
  invalid({"camera_type", "unknown"});
  invalid({"camera_id", -1});
  invalid({"stream_size", 5});
  invalid({"stream_name", std::vector<std::string>{"color"}});
  invalid({"stream_name", std::vector<std::string>{"color", "color"}});
  invalid({"stream_name", std::vector<std::string>{"color", ""}});
  invalid({"depth.source", "color"});
  invalid({"depth.format", "rgb8"});
  invalid({"color.format", "16UC1"});
  invalid({"color.width", 0});
  invalid({"color.height", 16385});
  invalid({"color.fps", 241});
  invalid({"buffer_count", 0});
  invalid({"buffer_count", 65});
  invalid({"dma_heap", ""});
  auto infrared = base;
  infrared.push_back({"color.source", "infrared1"});
  check(parse(infrared), "valid infrared source/default mono8 rejected");
  check_backend_selection();
}

void check_conversion_bounds(const qrb_camera::CameraFrame & valid_frame)
{
  auto frame = valid_frame;
  frame.timestamp = INT64_MAX;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 1); });
  frame.timestamp = INT64_MIN;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", -1); });
  frame.timestamp = -1;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 0); });
  frame.timestamp = (static_cast<int64_t>(INT32_MAX) + 1) * 1000000000LL;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 0); });
  frame.timestamp = static_cast<int64_t>(INT32_MAX) * 1000000000LL + 999999999;
  auto last = qrb_ros::camera::make_image(frame, "depth_optical_frame", 0);
  check(last->header.stamp.sec == INT32_MAX && last->header.stamp.nanosec == 999999999,
      "maximum ROS timestamp corrupted");
  frame.timestamp = valid_frame.timestamp;
  auto zero = qrb_ros::camera::make_image(frame, "depth_optical_frame", -frame.timestamp);
  check(zero->header.stamp.sec == 0 && zero->header.stamp.nanosec == 0,
      "zero ROS timestamp corrupted");
  frame.fd = -1;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 0); });
  frame = valid_frame;
  frame.size = 0;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 0); });
  frame = valid_frame;
  frame.height = 0;
  rejected([&] { qrb_ros::camera::make_image(frame, "depth_optical_frame", 0); });
  rejected([&] { qrb_ros::camera::make_camera_info(qrb_camera::CameraIntrinsicParam{}); });
}

// Timestamps, motion, pose, metadata JSON and calibration conversion. SDK-free, no DMA heap.
void check_small_data()
{
  qrb_camera::CameraDataStamp stamp;
  stamp.timestamp = 1234567890123;
  auto header = make_data_header(stamp, "depth", 0);
  check(header.stamp.sec == 1234 && header.stamp.nanosec == 567890123, "timestamp conversion");
  for (auto time : {INT64_MIN, INT64_MAX}) {
    stamp.timestamp = time;
    rejected([&] { make_data_header(stamp, "depth", time < 0 ? -1 : 1); });
  }
  stamp.timestamp = -1;
  rejected([&] { make_data_header(stamp, "depth", 0); });
  qrb_camera::CameraMotion motion;
  motion.source = "accel";
  motion.xyz[0] = 1;
  motion.xyz[1] = 2;
  motion.xyz[2] = 9.81;
  auto imu = make_motion(motion, "accel", 0);
  check(imu.orientation_covariance[0] == -1 && imu.angular_velocity_covariance[0] == -1 &&
            imu.linear_acceleration_covariance[0] == 0 && imu.linear_acceleration.z == 9.81,
      "accel semantics");
  motion.source = "gyro";
  imu = make_motion(motion, "gyro", 0);
  check(imu.linear_acceleration_covariance[0] == -1 && imu.angular_velocity_covariance[0] == 0 &&
            imu.angular_velocity.x == 1,
      "gyro semantics");
  motion.source = "other";
  rejected([&] { make_motion(motion, "gyro", 0); });
  motion.source = "gyro";
  motion.xyz[0] = std::numeric_limits<double>::quiet_NaN();
  rejected([&] { make_motion(motion, "gyro", 0); });
  qrb_camera::CameraPose pose;
  pose.rotation[3] = 1;
  pose.translation[2] = 3;
  check(make_pose(pose, "world", 0).pose.position.z == 3, "pose translation");
  pose.rotation[3] = 0;
  rejected([&] { make_pose(pose, "world", 0); });
  qrb_camera::CameraMetadata metadata;
  metadata.stamp.stream_name = "depth\n\t\"\\\x01";
  metadata.stamp.frame_number = UINT64_MAX;
  metadata.values.emplace_back("value\n\r\t\"\\", INT64_MIN);
  const auto json = make_metadata(metadata).data;
  check(json.find("\\u0001") != std::string::npos && json.find('\n') == std::string::npos,
      "JSON control escaping");
  const auto parsed = YAML::Load(json);
  check(parsed["stream"].as<std::string>() == metadata.stamp.stream_name &&
            parsed["frame_number"].as<uint64_t>() == UINT64_MAX &&
            parsed["values"][metadata.values[0].first].as<int64_t>() == INT64_MIN,
      "metadata values");
  qrb_camera::CameraCalibration calibration;
  // 90 degrees about Z, SDK column-major. Child (1,0,0) maps to parent (1,3,3).
  const double rotation[] = {0, 1, 0, -1, 0, 0, 0, 0, 1};
  std::copy(std::begin(rotation), std::end(rotation), calibration.rotation);
  calibration.translation[0] = 1;
  calibration.translation[1] = 2;
  calibration.translation[2] = 3;
  auto transform = make_calibration_transform(calibration, "parent", "child");
  auto q = transform.transform.rotation;
  auto p = tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)) * tf2::Vector3(1, 0, 0);
  check(std::abs(p.x()) < 1e-9 && std::abs(p.y() - 1) < 1e-9 &&
            transform.header.frame_id == "parent" && transform.child_frame_id == "child" &&
            transform.transform.translation.x == 1,
      "extrinsics direction/column-major");
  calibration.rotation[0] = 2;
  rejected([&] { make_calibration_transform(calibration, "parent", "child"); });
}

// Stream, reserved-topic, derived-output and point cloud rules of ConfigureParser. SDK-free.
void check_stream_rules()
{
  auto parse = [](std::vector<rclcpp::Parameter> params) {
    auto node = std::make_shared<rclcpp::Node>(
        "data_config", rclcpp::NodeOptions().parameter_overrides(params));
    ConfigureParser config(node.get());
    return config.init();
  };
  std::vector<rclcpp::Parameter> params{{"camera_type", "realsense"}, {"stream_size", 0},
      {"stream_name", std::vector<std::string>{}}, {"enable_accel", true}, {"enable_gyro", true}};
  check(parse(params), "motion-only config rejected");
  params.back() = rclcpp::Parameter("gyro_fps", 1001);
  check(!parse(params), "invalid motion rate accepted");
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 0},
            {"stream_name", std::vector<std::string>{}}}),
      "empty request accepted");
  check(parse({{"camera_type", "realsense"}, {"stream_size", 1},
            {"stream_name", std::vector<std::string>{"fisheye1"}}}),
      "fisheye rejected");
  for (const auto * name : {"metadata", "device_info", "points", "pose_velocity"}) {
    check(!parse({{"camera_type", "realsense"}, {"stream_size", 1},
              {"stream_name", std::vector<std::string>{name}},
              {std::string(name) + ".source", "depth"}}),
        "reserved topic accepted");
  }
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 2},
            {"stream_name", std::vector<std::string>{"depth", "depth_camera_info"}},
            {"depth_camera_info.source", "color"}}),
      "camera_info topic collision accepted");
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 1},
            {"stream_name", std::vector<std::string>{"color"}}, {"enable_pointcloud", true}}),
      "pointcloud without depth accepted");
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 2},
            {"stream_name", std::vector<std::string>{"depth", "depth_depth_scale"}},
            {"depth_depth_scale.source", "color"}}),
      "depth_scale topic collision accepted");
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 2},
            {"stream_name", std::vector<std::string>{"depth", "depth_filtered_camera_info"}},
            {"depth_filtered_camera_info.source", "color"}, {"depth_spatial_filter", true}}),
      "derived camera_info collision accepted");
  check(parse({{"camera_type", "realsense"}, {"stream_size", 2},
            {"stream_name", std::vector<std::string>{"depth", "rgb_alias"}},
            {"rgb_alias.source", "color"}, {"enable_pointcloud", true}, {"pointcloud_color", true},
            {"pointcloud_color_stream", "rgb_alias"}, {"align_to", "depth"},
            {"depth_spatial_filter", true}}),
      "valid alias/derived/cloud config rejected");
  check(parse({{"camera_type", "realsense"}, {"stream_size", 7},
            {"stream_name", std::vector<std::string>{"color", "depth", "infrared1", "infrared2",
                                "fisheye1", "fisheye2", "confidence"}}}),
      "seven-source config rejected");
  check(!parse({{"camera_type", "realsense"}, {"stream_size", 9},
            {"stream_name", std::vector<std::string>{"color", "depth", "infrared1", "infrared2",
                                "fisheye1", "fisheye2", "confidence", "x", "y"}}}),
      "matched-count oversized stream config accepted");
}

// Point cloud and metadata/image timestamps over a real DMA lease. Needs /dev/dma_heap/system.
void check_cloud_lease()
{
  auto pool = std::make_unique<qrb_camera::DmaBufferPool>("/dev/dma_heap/system", 4096, 1);
  auto lease = pool->acquire();
  float xyz[] = {1, 2, 3, 4, 5, 6};
  lease->write_cpu(
      sizeof(xyz), [&](uint8_t * out, std::size_t used) { std::memcpy(out, xyz, used); });
  qrb_camera::CameraPointCloud frame;
  frame.fd = lease->fd;
  frame.size = 4096;
  frame.width = 2;
  frame.height = 1;
  frame.point_step = 12;
  frame.row_step = 24;
  frame.buffer_owner = lease;
  const int fd = frame.fd;
  auto message = make_pointcloud(frame, "depth_optical", 0);
  check(message->data_fd->fd() == fd && !pool->acquire(), "cloud did not borrow pool lease");
  for (const int64_t timestamp : {1795752210132423168LL, 1795752210132423169LL}) {
    qrb_camera::CameraFrame image_frame;
    image_frame.fd = lease->fd;
    image_frame.size = 4096;
    image_frame.width = 2;
    image_frame.height = 1;
    image_frame.format = "16UC1";
    image_frame.buffer_owner = lease;
    image_frame.timestamp = timestamp;
    const auto image = make_image(image_frame, "depth_optical", 0);
    qrb_camera::CameraMetadata metadata;
    metadata.stamp.timestamp = timestamp;
    const auto raw_timestamp = YAML::Load(make_metadata(metadata).data)["timestamp_ns"].Scalar();
    const int64_t image_timestamp =
        static_cast<int64_t>(image->header.stamp.sec) * 1000000000LL + image->header.stamp.nanosec;
    check(
        raw_timestamp == std::to_string(timestamp) && std::stoll(raw_timestamp) == image_timestamp,
        "metadata/image exact large timestamp mismatch");
  }
  sensor_msgs::msg::PointCloud2 standard;
  rclcpp::TypeAdapter<qrb_ros::transport::type::PointCloud2,
      sensor_msgs::msg::PointCloud2>::convert_to_ros_message(*message, standard);
  check(standard.data.size() == sizeof(xyz) &&
            std::memcmp(standard.data.data(), xyz, sizeof(xyz)) == 0,
      "cloud payload/allocation mismatch");
  auto invalid = frame;
  invalid.row_step = 23;
  rejected([&] { make_pointcloud(invalid, "depth", 0); });
  invalid = frame;
  invalid.size = 23;
  rejected([&] { make_pointcloud(invalid, "depth", 0); });
  invalid = frame;
  invalid.buffer_owner.reset();
  rejected([&] { make_pointcloud(invalid, "depth", 0); });
  invalid = {};
  frame.buffer_owner.reset();
  lease.reset();
  pool.reset();
  check(fcntl(fd, F_GETFD) != -1, "stop invalidated cloud lease");
  message.reset();
  check(fcntl(fd, F_GETFD) == -1, "final lease did not close fd");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    check_parser();
    check_small_data();
    check_stream_rules();
    if (access("/dev/dma_heap/system", R_OK | W_OK) != 0) {
      std::cout << "SKIP: parser and conversion checks passed; /dev/dma_heap/system unavailable\n";
      rclcpp::shutdown();
      return 77;
    }
    check_cloud_lease();
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.parameter_overrides({{"camera_type", "realsense"}, {"stream_size", 2},
        {"stream_name", std::vector<std::string>{"color", "depth"}}});
    auto publisher_node = std::make_shared<rclcpp::Node>("synthetic_realsense", options);
    qrb_ros::camera::ConfigureParser parser(publisher_node.get());
    check(parser.init(), "RealSense parser requires legacy YAML");
    check(parser.get_camera_param().stream_formats == std::vector<std::string>{"rgb8", "16UC1"},
        "default formats mismatch");
    auto consumer_node = std::make_shared<rclcpp::Node>(
        "synthetic_consumers", rclcpp::NodeOptions().use_intra_process_comms(true));
    std::shared_ptr<const Image> retained_a, retained_b;
    std::shared_ptr<const sensor_msgs::msg::CameraInfo> retained_info;
    auto a = consumer_node->create_subscription<Image>(
        "synthetic_depth", 4, [&](std::shared_ptr<const Image> image) { retained_a = image; });
    auto b = consumer_node->create_subscription<Image>(
        "synthetic_depth", 4, [&](std::shared_ptr<const Image> image) { retained_b = image; });
    auto info_subscription =
        consumer_node->create_subscription<sensor_msgs::msg::CameraInfo>("synthetic_depth_info", 4,
            [&](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) { retained_info = info; });
    auto publisher = publisher_node->create_publisher<Image>("synthetic_depth", 4);
    auto info_publisher =
        publisher_node->create_publisher<sensor_msgs::msg::CameraInfo>("synthetic_depth_info", 4);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(publisher_node);
    executor.add_node(consumer_node);
    const auto layout = qrb_camera::image_layout(129, 33, "16UC1");
    auto pool = std::make_unique<qrb_camera::DmaBufferPool>("/dev/dma_heap/system", layout.size, 1);
    auto buffer = pool->acquire();
    std::vector<uint8_t> data(129 * 2 * 33, 0x45);
    buffer->copy_rows(data.data(), data.size(), 258, 258, 33, layout.stride);
    qrb_camera::CameraFrame frame{};
    frame.fd = buffer->fd;
    frame.size = layout.size;
    frame.width = 129;
    frame.height = 33;
    frame.stride = layout.stride;
    frame.slice = layout.slice;
    frame.format = "16UC1";
    frame.timestamp = 1234567890123LL;
    frame.buffer_owner = buffer;
    qrb_camera::CameraIntrinsicParam intrinsic{};
    intrinsic.width = 129;
    intrinsic.height = 33;
    intrinsic.distortion_model = "plumb_bob";
    intrinsic.distortion_params = {0.1, 0.2, 0.3, 0.4, 0.5};
    intrinsic.camera_matrix[0] = 150;
    intrinsic.camera_matrix[4] = 151;
    intrinsic.camera_matrix[2] = 62.3;
    intrinsic.camera_matrix[5] = 15.1;
    intrinsic.camera_matrix[8] = 1;
    intrinsic.projection_matrix[0] = 150;
    intrinsic.projection_matrix[5] = 151;
    intrinsic.projection_matrix[2] = 62.3;
    intrinsic.projection_matrix[6] = 15.1;
    intrinsic.projection_matrix[10] = 1;
    check_conversion_bounds(frame);
    auto image = qrb_ros::camera::make_image(frame, "depth_optical_frame", 1000);
    auto info = qrb_ros::camera::make_camera_info(intrinsic);
    info.header = image->header;
    check(info.k[2] == 62.3 && info.k[5] == 15.1 && info.r[0] == 1 && info.r[4] == 1 &&
              info.r[8] == 1,
        "intrinsics recentered or incorrect rectification");
    const int fd = buffer->fd;
    publisher->publish(std::move(image));
    info_publisher->publish(info);
    frame.buffer_owner.reset();
    buffer.reset();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while ((!retained_a || !retained_b || !retained_info) &&
           std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(retained_a && retained_b && retained_info, "intra-process messages not received");
    check(retained_a->dmabuf->fd() == fd && retained_b->dmabuf->fd() == fd,
        "IPC made another DMA buffer");
    check(retained_info->header == retained_a->header &&
              retained_info->width == static_cast<uint32_t>(retained_a->width) &&
              retained_info->height == static_cast<uint32_t>(retained_a->height),
        "image/info metadata mismatch");
    check(!pool->acquire(), "pool reused published frame");
    sensor_msgs::msg::Image standard;
    rclcpp::TypeAdapter<Image, sensor_msgs::msg::Image>::convert_to_ros_message(
        *retained_a, standard);
    check(standard.data[0] == 0x45 && standard.step == layout.stride, "DMA pixel/stride mismatch");
    retained_a.reset();
    check(!pool->acquire(), "pool reused slow consumer frame");
    pool.reset();
    check(fcntl(fd, F_GETFD) != -1, "shutdown invalidated retained frame");
    auto retained_dmabuf = retained_b->dmabuf;
    retained_b.reset();
    check(fcntl(fd, F_GETFD) != -1, "retained dmabuf lost its lease");
    retained_dmabuf.reset();
    check(fcntl(fd, F_GETFD) == -1, "last consumer did not close fd");
    rclcpp::shutdown();
    std::cout << "PASS: parser, data conversion, cloud DMA lease, actual IPC DMA lease, two "
                 "consumers, "
                 "CameraInfo, shutdown\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
