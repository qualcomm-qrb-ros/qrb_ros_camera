// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
// SDK-free tests: synthetic device profiles, request validation, capability JSON, point packing.
#include "qrb_camera/realsense_support.hpp"

#include <climits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace qrb_camera;
using namespace qrb_camera::realsense;

static void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static ProfileDesc video(const char * source,
    const char * encoding,
    uint32_t w,
    uint32_t h,
    uint32_t fps,
    const char * sdk = "x")
{
  ProfileDesc p;
  p.sensor = "sensor";
  p.source = source;
  p.encoding = encoding;
  p.sdk_format = sdk;
  p.width = w;
  p.height = h;
  p.fps = fps;
  return p;
}
static ProfileDesc motion(const char * source, uint32_t fps)
{
  ProfileDesc p;
  p.sensor = "Motion Module";
  p.source = source;
  p.sdk_format = "motion_xyz32f";
  p.fps = fps;
  return p;
}
static StreamParam stream(const char * name,
    const char * source,
    const char * format,
    uint32_t w = 640,
    uint32_t h = 480,
    uint32_t fps = 30)
{
  StreamParam s{};
  s.name = name;
  s.source = source;
  s.format = format;
  s.width = w;
  s.height = h;
  s.frame_rate = fps;
  return s;
}

int main()
{
  try {
    CameraParam base;
    base.track_params = {stream("color", "color", "rgb8"), stream("depth", "depth", "16UC1")};
    check(validate_options(base).empty(), "valid base rejected");

    // Motion-only is valid, an empty request is not.
    CameraParam motion_only;
    motion_only.realsense.enable_accel = true;
    motion_only.realsense.enable_gyro = true;
    check(validate_options(motion_only).empty(), "motion-only rejected");
    check(!validate_options(CameraParam{}).empty(), "empty request accepted");
    CameraParam pose_only;
    pose_only.realsense.enable_pose = true;
    check(validate_options(pose_only).empty(), "pose-only rejected");

    // Image count and naming.
    CameraParam many;
    const char * sources[] = {
        "color", "depth", "infrared1", "infrared2", "fisheye1", "fisheye2", "confidence"};
    for (int i = 0; i < 7; ++i) {
      many.track_params.push_back(stream(sources[i], sources[i],
          std::string(sources[i]) == "color" ?
              "rgb8" :
              (std::string(sources[i]) == "depth" ? "16UC1" : "mono8")));
    }
    check(validate_options(many).empty(), "7 sources rejected");
    many.track_params.push_back(stream("extra", "color", "rgb8"));
    check(!validate_options(many).empty(), "duplicate source accepted");
    auto reserved = base;
    reserved.track_params[0].name = "accel";
    check(!validate_options(reserved).empty(), "reserved name accepted");
    auto bad_format = base;
    bad_format.track_params.push_back(stream("f1", "fisheye1", "mono16"));
    check(!validate_options(bad_format).empty(), "mono16 fisheye accepted");

    // Dependencies of derived outputs.
    auto cloud = base;
    cloud.realsense.enable_pointcloud = true;
    cloud.realsense.pointcloud_color = true;
    check(validate_options(cloud).empty(), "valid cloud rejected");
    auto cloud_bad = cloud;
    cloud_bad.realsense.pointcloud_color_stream = "depth";
    check(!validate_options(cloud_bad).empty(), "cloud color from depth accepted");
    cloud_bad = cloud;
    cloud_bad.realsense.pointcloud_buffer_count = 0;
    check(!validate_options(cloud_bad).empty(), "empty cloud pool accepted");
    cloud_bad = cloud;
    cloud_bad.realsense.pointcloud_every_n = 0;
    check(!validate_options(cloud_bad).empty(), "every_n 0 accepted");
    auto align = base;
    align.realsense.align_to = "color";
    check(validate_options(align).empty(), "align rejected");
    align.track_params.pop_back();
    check(!validate_options(align).empty(), "align without depth accepted");
    auto filter = base;
    filter.realsense.depth_hole_filling = true;
    check(validate_options(filter).empty(), "filter rejected");
    filter.track_params.erase(filter.track_params.begin() + 1);
    check(!validate_options(filter).empty(), "filter without depth accepted");
    auto collide = base;
    collide.realsense.depth_spatial_filter = true;
    collide.track_params[0].name = "depth_filtered";
    check(!validate_options(collide).empty(), "derived name collision accepted");
    check(aligned_name("color", "depth") == "color_aligned_to_depth" &&
              filtered_name("depth") == "depth_filtered",
        "derived naming");

    // Strict profile matching.
    std::vector<ProfileDesc> profiles{video("color", "rgb8", 640, 480, 30),
        video("depth", "16UC1", 640, 480, 30), video("depth", "16UC1", 848, 480, 60),
        video("fisheye1", "mono8", 848, 800, 30, "raw8"), motion("accel", 63), motion("accel", 250),
        motion("gyro", 200), motion("gyro", 400)};
    check(validate_against_profiles(base, profiles).empty(), "supported combination rejected");
    auto wrong = base;
    wrong.track_params[0].frame_rate = 60;
    check(!validate_against_profiles(wrong, profiles).empty(), "wrong fps accepted");
    wrong = base;
    wrong.track_params[1].width = 641;
    check(!validate_against_profiles(wrong, profiles).empty(), "wrong width accepted");
    wrong = base;
    wrong.track_params[0].format = "bgr8";
    check(!validate_against_profiles(wrong, profiles).empty(), "wrong format accepted");
    auto fisheye = base;
    fisheye.track_params.push_back(stream("f1", "fisheye1", "mono8", 848, 800, 30));
    check(validate_against_profiles(fisheye, profiles).empty(), "fisheye RAW8 as mono8 rejected");
    check(resolve_video_profile(fisheye.track_params[2], profiles)->sdk_format == "raw8",
        "fisheye profile resolves to device format");
    check(validate_against_profiles(motion_only, profiles).empty(), "accel/gyro any fps rejected");
    motion_only.realsense.accel_fps = 250;
    motion_only.realsense.gyro_fps = 400;
    check(validate_against_profiles(motion_only, profiles).empty(), "supported motion rejected");
    motion_only.realsense.gyro_fps = 100;
    check(
        !validate_against_profiles(motion_only, profiles).empty(), "unsupported gyro fps accepted");
    check(!validate_against_profiles(pose_only, profiles).empty(),
        "pose without device stream accepted");

    // Capability JSON.
    DeviceDesc device;
    device.name = "D435I \"quoted\"\n";
    device.serial_number = "123";
    SelectedDesc selected{"color", profiles[0]};
    MotionIntrinsicsDesc intrinsics;
    intrinsics.name = "accel";
    intrinsics.data[0] = 1.0f;
    intrinsics.noise_variances[0] = std::nanf("");
    DerivedDesc derived{"color_aligned_to_depth", "color", "aligned", "depth"};
    auto json = capabilities_json(device, profiles, {selected}, {intrinsics}, {derived}, 0.001);
    check(json.find("\\\"quoted\\\"\\n") != std::string::npos, "JSON escaping");
    check(json.find("\"motion_intrinsics\":{\"accel\"") != std::string::npos, "motion intrinsics");
    CameraCalibration cal;
    cal.from_stream = "color";
    cal.to_stream = "depth";
    cal.rotation[0] = 1;
    cal.rotation[4] = 1;
    cal.rotation[8] = 1;
    cal.translation[0] = 0.015;
    auto with_ext = capabilities_json(device, profiles, {selected}, {}, {}, 0.001, {cal});
    check(with_ext.find("\"extrinsics\":[{\"from\":\"color\",\"to\":\"depth\",\"rotation\":[1,0,0,"
                        "0,1,0,0,0,1],\"translation\":[0.015,0,0]}]") != std::string::npos,
        "extrinsics in JSON");
    check(json.find("null") != std::string::npos, "NaN becomes null");
    check(json.find("\"coordinate_stream\":\"depth\"") != std::string::npos, "derived entry");
    check(json.find("\"selected\":[{\"name\":\"color\"") != std::string::npos, "selected profiles");
    check(capabilities_json(device, profiles, {}, {}, {}, 0.0).find("motion_intrinsics") ==
              std::string::npos,
        "intrinsics omitted when unavailable");

    // Independent hardware clocks never share an offset; one clock keeps relative time.
    {
      HardwareClockAnchors anchors;
      const int64_t depth_raw = 5000000000LL, imu_raw = 123000000000000LL;
      const int64_t depth0 = anchors.to_wall(0, depth_raw, 1700000000000000000LL);
      const int64_t imu0 = anchors.to_wall(2, imu_raw, 1700000000100000000LL);
      check(depth0 == 1700000000000000000LL && imu0 == 1700000000100000000LL, "anchor per clock");
      // Later frames of each clock keep their own spacing regardless of arrival jitter.
      check(anchors.to_wall(0, depth_raw + 33000000, 1700000000500000000LL) == depth0 + 33000000,
          "same clock keeps relative time");
      check(anchors.to_wall(2, imu_raw + 5000000, 1700000000900000000LL) == imu0 + 5000000,
          "second clock keeps relative time");
      check(
          anchors.to_wall(0, depth_raw + 66000000, 0) == depth0 + 66000000, "anchor set only once");
      // A frame of clock 1 arriving after clock 0 is anchored on its own arrival.
      check(anchors.to_wall(1, 77, 1700000000200000000LL) == 1700000000200000000LL,
          "new clock not polluted by others");
    }
    {
      ProfileDesc p = video("depth", "16UC1", 640, 480, 30);
      p.sdk_stream = 1;
      p.sdk_format_id = 1;
      auto j = capabilities_json(DeviceDesc{}, {p}, {SelectedDesc{"depth", p}}, {}, {}, 0.0);
      check(j.find("\"sdk_stream\":1") != std::string::npos &&
                j.find("\"sdk_format_id\":1") != std::string::npos,
          "numeric sdk ids in profile JSON");
    }
    // ROS topic suffix collisions.
    {
      for (const char * fixed : {"metadata", "device_info", "points", "pose_velocity",
               "pose_acceleration", "pose_details", "pointcloud"}) {
        auto reserved_name = base;
        reserved_name.track_params[0].name = fixed;
        check(!validate_options(reserved_name).empty(), "fixed topic name accepted");
      }
      auto info = base;  // raw stream named like another stream's info topic
      info.track_params.push_back(stream("ir", "infrared1", "mono8"));
      info.track_params[2].name = "color_camera_info";
      check(!validate_options(info).empty(), "raw info topic collision accepted");
      auto scale = base;
      scale.track_params.push_back(stream("depth_depth_scale", "infrared1", "mono8"));
      scale.track_params[0].name = "depth_depth_scale";
      scale.track_params[2].name = "x";
      check(!validate_options(scale).empty(), "duplicate name accepted");
      scale = base;
      scale.track_params.push_back(stream("depth_scale", "infrared1", "mono8"));
      check(validate_options(scale).empty(), "legal alias rejected");
      scale.track_params[2].name = "color_depth_scale";
      check(!validate_options(scale).empty(), "raw scale topic collision accepted");
      auto derived_info = base;  // derived depth_filtered_camera_info collides with a raw stream
      derived_info.realsense.depth_spatial_filter = true;
      derived_info.track_params.push_back(
          stream("depth_filtered_camera_info", "infrared1", "mono8"));
      check(!validate_options(derived_info).empty(), "derived info topic collision accepted");
      auto derived_raw = base;
      derived_raw.realsense.align_to = "depth";
      derived_raw.track_params.push_back(stream("color_aligned_to_depth", "infrared1", "mono8"));
      check(!validate_options(derived_raw).empty(), "derived name collision accepted");
      auto alias = base;
      alias.realsense.align_to = "depth";
      alias.realsense.depth_spatial_filter = true;
      alias.track_params.push_back(stream("rgb_alias", "infrared1", "mono8"));
      check(validate_options(alias).empty(), "legal alias with derived rejected");
      auto every = cloud;
      every.realsense.pointcloud_every_n = 1000;
      check(validate_options(every).empty(), "every_n 1000 rejected");
      every.realsense.pointcloud_every_n = 1001;
      check(!validate_options(every).empty(), "every_n above ROS limit accepted");
    }
    // Extreme sizes.
    {
      bool thrown = false;
      try {
        pointcloud_layout(16384, 16384, true);
      } catch (const std::invalid_argument &) {
        thrown = true;
      }
      check(thrown, "oversized pool_size accepted");
      check(pointcloud_layout(1280, 720, true).pool_size < static_cast<std::size_t>(INT_MAX),
          "normal cloud rejected");
      const float v[3] = {1, 1, 1}, t[2] = {0, 0};
      uint8_t buf[64] = {}, px[12] = {};
      auto rejects = [&](std::size_t count, std::size_t out_size, const ColorSource * c) {
        try {
          pack_point_cloud(buf, out_size, v, t, count, c);
        } catch (const std::invalid_argument &) {
          return true;
        }
        return false;
      };
      ColorSource ok{px, 2, 2, 6, false, 12};
      check(!rejects(1, 64, &ok), "valid pack rejected");
      check(rejects(SIZE_MAX / 8, 64, nullptr), "count overflow accepted");
      check(rejects(SIZE_MAX / 16 + 1, 64, &ok), "colored count overflow accepted");
      auto bad = ok;
      bad.width = 0;
      check(rejects(1, 64, &bad), "zero color width accepted");
      bad = ok;
      bad.height = 0;
      check(rejects(1, 64, &bad), "zero color height accepted");
      bad = ok;
      bad.stride = 5;
      check(rejects(1, 64, &bad), "stride below row bytes accepted");
      bad = ok;
      bad.size = 11;
      check(rejects(1, 64, &bad), "short color buffer accepted");
      bad = ok;
      bad.stride = SIZE_MAX / 2;
      bad.size = 12;
      check(rejects(1, 64, &bad), "huge stride accepted");
    }
    // Point cloud layout and packing.
    auto xyz_layout = pointcloud_layout(4, 3, false);
    check(xyz_layout.point_step == 12 && xyz_layout.row_step == 48 && xyz_layout.size == 144 &&
              xyz_layout.pool_size == 4096,
        "xyz layout");
    auto rgb_layout = pointcloud_layout(4, 3, true);
    check(rgb_layout.point_step == 16 && rgb_layout.row_step == 64 && rgb_layout.size == 192,
        "rgb layout");
    const float vertices[] = {1, 2, 3, 0, 0, 0, 4, 5, 6, std::nanf(""), 1, 1};
    const float uv[] = {0.0f, 0.0f, 0.5f, 0.5f, 1.0f, 1.0f, 0.5f, 0.5f};
    uint8_t color_pixels[2 * 2 * 3 + 2] = {};  // 2x2, stride 6 + 0 pad (kept contiguous)
    // pixel(0,0)=R10 G20 B30, pixel(1,1)=R40 G50 B60 (rgb order)
    color_pixels[0] = 10;
    color_pixels[1] = 20;
    color_pixels[2] = 30;
    color_pixels[9] = 40;
    color_pixels[10] = 50;
    color_pixels[11] = 60;
    ColorSource texture{color_pixels, 2, 2, 6, false};
    uint8_t out[4 * 16];
    pack_point_cloud(out, sizeof(out), vertices, uv, 4, &texture);
    float value[4];
    std::memcpy(value, out, 16);
    check(value[0] == 1 && value[1] == 2 && value[2] == 3, "valid point");
    uint32_t rgb;
    std::memcpy(&rgb, out + 12, 4);
    check(rgb == ((10u << 16) | (20u << 8) | 30u), "rgb packed 0x00RRGGBB");
    std::memcpy(value, out + 16, 16);
    check(std::isnan(value[0]) && std::isnan(value[1]) && std::isnan(value[2]),
        "zero depth is "
        "NaN");
    std::memcpy(&rgb, out + 28, 4);
    check(rgb == 0, "invalid point has no color");
    std::memcpy(&rgb, out + 44, 4);
    check(rgb == ((40u << 16) | (50u << 8) | 60u), "clamped texture edge");
    std::memcpy(value, out + 48, 16);
    check(std::isnan(value[0]), "NaN vertex stays NaN");
    ColorSource bgr = texture;
    bgr.bgr = true;
    pack_point_cloud(out, sizeof(out), vertices, uv, 4, &bgr);
    std::memcpy(&rgb, out + 12, 4);
    check(rgb == ((30u << 16) | (20u << 8) | 10u), "bgr source swapped");
    uint8_t plain[4 * 12];
    pack_point_cloud(plain, sizeof(plain), vertices, nullptr, 4, nullptr);
    std::memcpy(value, plain + 24, 12);
    check(value[0] == 4 && value[2] == 6, "xyz packing");
    bool rejected = false;
    try {
      pack_point_cloud(plain, 10, vertices, nullptr, 4, nullptr);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    check(rejected, "short output rejected");

    // Freshness of stream members: a repeat of the last accepted member is never fresh.
    MemberIdentity last;
    check(is_fresh_member(last, 10, 100), "first member is fresh");
    last = MemberIdentity{true, 10, 100};
    check(!is_fresh_member(last, 10, 100), "same frame number and timestamp is a repeat");
    check(!is_fresh_member(last, 9, 90), "older member is a repeat");
    check(!is_fresh_member(last, 11, 100), "new frame number with same timestamp is a repeat");
    check(!is_fresh_member(last, 10, 101), "same frame number with new timestamp is a repeat");
    check(is_fresh_member(last, 11, 101), "advancing member is fresh");
    std::cout << "PASS: RealSense option validation, strict profile matching, capability JSON, "
                 "point packing, member freshness\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
