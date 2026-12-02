/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
// SDK-free helpers for the RealSense backend: request validation against discovered
// profiles, capability JSON and point cloud packing. Kept header-only so they can be
// unit tested without librealsense or a device.
#ifndef QRB_CAMERA__REALSENSE_SUPPORT_HPP_
#define QRB_CAMERA__REALSENSE_SUPPORT_HPP_

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <locale>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera_interface/camera_interface.hpp"

namespace qrb_camera
{
namespace realsense
{
constexpr std::size_t kMaxImageStreams = 8;
constexpr uint32_t kMaxFps = 240;
constexpr uint32_t kMaxMotionFps = 1000;
constexpr uint32_t kMaxPoolBuffers = 64;
constexpr uint32_t kMaxPointcloudEveryN = 1000;  // matches the ROS parameter limit

// One entry of the per-sensor stream profile list reported by the device.
struct ProfileDesc
{
  std::string sensor;
  std::string source;      // color, depth, infrared1/2, fisheye1/2, confidence, accel, gyro, pose
  std::string encoding;    // rgb8, bgr8, 16UC1, mono8, mono16 or "" if no supported mapping
  std::string sdk_format;  // SDK format name, always present
  int sdk_stream{0};       // rs2_stream value
  int sdk_stream_index{0};
  int sdk_format_id{0};  // rs2_format value
  int sensor_index{-1};  // position in device.query_sensors(); identifies the hardware clock
  uint32_t width{0};     // 0 for motion/pose
  uint32_t height{0};
  uint32_t fps{0};
  bool is_default{false};
};

struct DeviceDesc
{
  std::string name, serial_number, firmware_version, product_id, usb_type, physical_port;
};

// A profile that was actually selected by the pipeline.
struct SelectedDesc
{
  std::string name;  // published stream name
  ProfileDesc profile;
};

struct MotionIntrinsicsDesc
{
  std::string name;  // accel or gyro
  float data[12]{};  // 3x4 row-major, scale/cross-axis and bias in the last column
  float noise_variances[3]{};
  float bias_variances[3]{};
};

struct DerivedDesc
{
  std::string name;
  std::string derived_from;
  std::string kind;  // aligned or filtered
  std::string coordinate_stream;
};

inline bool is_image_source(const std::string & source)
{
  return source == "color" || source == "depth" || source == "infrared1" || source == "infrared2" ||
         source == "fisheye1" || source == "fisheye2" || source == "confidence";
}

// Encodings accepted per source. fisheye/confidence "mono8" resolves to whichever of
// Y8 or RAW8 the device really advertises (see ProfileDesc::sdk_format_id).
inline bool encoding_allowed(const std::string & source, const std::string & encoding)
{
  if (source == "color") {
    return encoding == "rgb8" || encoding == "bgr8";
  }
  if (source == "depth") {
    return encoding == "16UC1";
  }
  if (source == "infrared1" || source == "infrared2") {
    return encoding == "mono8" || encoding == "mono16";
  }
  if (source == "fisheye1" || source == "fisheye2" || source == "confidence") {
    return encoding == "mono8";
  }
  return false;
}

inline std::string aligned_name(const std::string & stream_name, const std::string & target)
{
  return stream_name + "_aligned_to_" + target;
}
inline std::string filtered_name(const std::string & stream_name)
{
  return stream_name + "_filtered";
}

inline const StreamParam * find_stream(const CameraParam & param, const std::string & name)
{
  for (const auto & stream : param.track_params) {
    if (stream.name == name) {
      return &stream;
    }
  }
  return nullptr;
}
inline const StreamParam * find_source(const CameraParam & param, const std::string & source)
{
  for (const auto & stream : param.track_params) {
    if (stream.source == source) {
      return &stream;
    }
  }
  return nullptr;
}

// Device independent validation. Returns an empty string on success.
inline std::string validate_options(const CameraParam & param)
{
  const auto & o = param.realsense;
  if (!param.snapshot_params.empty() || !param.video_params.empty()) {
    return "RealSense supports track streams only";
  }
  if (param.dma_heap.empty()) {
    return "empty DMA heap path";
  }
  if (param.buffer_count == 0 || param.buffer_count > kMaxPoolBuffers) {
    return "buffer_count out of range";
  }
  if (param.track_params.size() > kMaxImageStreams) {
    return "more than 8 image streams";
  }
  const bool motion = o.enable_accel || o.enable_gyro || o.enable_pose;
  if (param.track_params.empty() && !motion) {
    return "no image or motion stream requested";
  }
  // Fixed ROS topic suffixes plus the data stream names; custom stream names must not hit them.
  const std::set<std::string> fixed_topics{"accel", "gyro", "pose", "pointcloud", "metadata",
      "device_info", "points", "pose_velocity", "pose_acceleration", "pose_details"};
  std::set<std::string> names = fixed_topics;
  std::set<std::string> sources;
  for (const auto & stream : param.track_params) {
    if (!is_image_source(stream.source)) {
      return "unsupported stream source: " + stream.source;
    }
    if (!encoding_allowed(stream.source, stream.format)) {
      return "format " + stream.format + " not supported for source " + stream.source;
    }
    if (stream.name.empty() || !names.insert(stream.name).second) {
      return "empty, reserved or duplicate stream name: " + stream.name;
    }
    if (!sources.insert(stream.source).second) {
      return "duplicate source: " + stream.source;
    }
    if (stream.width == 0 || stream.height == 0 || stream.width > 16384 || stream.height > 16384) {
      return "invalid image dimensions for " + stream.name;
    }
    if (stream.frame_rate == 0 || stream.frame_rate > kMaxFps) {
      return "invalid fps for " + stream.name;
    }
  }
  if (o.accel_fps > kMaxMotionFps || o.gyro_fps > kMaxMotionFps || o.pose_fps > kMaxMotionFps) {
    return "motion/pose fps out of range";
  }
  const StreamParam * depth = find_source(param, "depth");
  const StreamParam * color = find_source(param, "color");
  if (o.enable_pointcloud) {
    if (o.pointcloud_every_n == 0 || o.pointcloud_every_n > kMaxPointcloudEveryN) {
      return "pointcloud_every_n out of range";
    }
    if (o.pointcloud_buffer_count == 0 || o.pointcloud_buffer_count > kMaxPoolBuffers) {
      return "pointcloud_buffer_count out of range";
    }
    const auto * d = find_stream(param, o.pointcloud_depth_stream);
    if (!d || d->source != "depth") {
      return "pointcloud_depth_stream is not a depth stream";
    }
    if (o.pointcloud_color) {
      const auto * c = find_stream(param, o.pointcloud_color_stream);
      if (!c || c->source != "color") {
        return "pointcloud_color_stream is not a color stream";
      }
    }
  }
  if (!o.align_to.empty()) {
    if (o.align_to != "depth" && o.align_to != "color") {
      return "align_to must be depth or color";
    }
    if (!depth || !color) {
      return "align_to requires both depth and color streams";
    }
  }
  if ((o.depth_spatial_filter || o.depth_temporal_filter || o.depth_hole_filling) && !depth) {
    return "depth filters require a depth stream";
  }
  // Derived names must not collide with published names.
  std::vector<std::string> derived;
  if (!o.align_to.empty() && depth && color) {
    derived.push_back(aligned_name(o.align_to == "depth" ? color->name : depth->name, o.align_to));
  }
  if ((o.depth_spatial_filter || o.depth_temporal_filter || o.depth_hole_filling) && depth) {
    derived.push_back(filtered_name(depth->name));
  }
  for (const auto & name : derived) {
    if (!names.insert(name).second) {
      return "derived stream name collision: " + name;
    }
  }
  // Every published image N also owns N_camera_info and N_depth_scale (conservatively for all
  // images). Check the complete topic suffix set for collisions, including info/scale names.
  std::set<std::string> topics = fixed_topics;
  std::vector<std::string> images;
  for (const auto & stream : param.track_params) {
    images.push_back(stream.name);
  }
  images.insert(images.end(), derived.begin(), derived.end());
  for (const auto & name : images) {
    for (const char * suffix : {"", "_camera_info", "_depth_scale"}) {
      if (!topics.insert(name + suffix).second) {
        return "topic name collision: " + name + suffix;
      }
    }
  }
  return {};
}

// Strict check of the request against discovered device profiles.
inline std::string validate_against_profiles(const CameraParam & param,
    const std::vector<ProfileDesc> & profiles)
{
  for (const auto & stream : param.track_params) {
    bool found = false;
    for (const auto & p : profiles) {
      if (p.source == stream.source && p.encoding == stream.format && p.width == stream.width &&
          p.height == stream.height && p.fps == stream.frame_rate) {
        found = true;
        break;
      }
    }
    if (!found) {
      return "device has no profile for " + stream.name + " (" + stream.source + " " +
             stream.format + " " + std::to_string(stream.width) + "x" +
             std::to_string(stream.height) + "@" + std::to_string(stream.frame_rate) + ")";
    }
  }
  const auto & o = param.realsense;
  const struct
  {
    bool enabled;
    const char * source;
    uint32_t fps;
  } motion[] = {{o.enable_accel, "accel", o.accel_fps}, {o.enable_gyro, "gyro", o.gyro_fps},
      {o.enable_pose, "pose", o.pose_fps}};
  for (const auto & m : motion) {
    if (!m.enabled) {
      continue;
    }
    bool any = false, match = false;
    for (const auto & p : profiles) {
      if (p.source != m.source) {
        continue;
      }
      any = true;
      if (m.fps == 0 || p.fps == m.fps) {
        match = true;
      }
    }
    if (!any) {
      return std::string("device has no ") + m.source + " stream";
    }
    if (!match) {
      return std::string("device has no ") + m.source + " profile at " + std::to_string(m.fps) +
             " Hz";
    }
  }
  return {};
}

// First discovered profile that satisfies a video request (provides the SDK format to use).
inline const ProfileDesc * resolve_video_profile(const StreamParam & stream,
    const std::vector<ProfileDesc> & profiles)
{
  for (const auto & p : profiles) {
    if (p.source == stream.source && p.encoding == stream.format && p.width == stream.width &&
        p.height == stream.height && p.fps == stream.frame_rate) {
      return &p;
    }
  }
  return nullptr;
}

// ---------------------------------------------------------------- frame freshness
// Last accepted member of one image stream. A frameset can carry an earlier member of a stream
// (same SDK frame number and timestamp) next to a new member of another stream; that is a repeat.
struct MemberIdentity
{
  bool seen{false};
  uint64_t frame_number{0};
  int64_t timestamp{0};  // published timestamp (ns) of the accepted member
};

// The first member is fresh. Later members are fresh only when both the frame number and the
// timestamp advance; equal or older members are repeats and must not be published again.
inline bool is_fresh_member(const MemberIdentity & last, uint64_t frame_number, int64_t timestamp)
{
  return !last.seen || (frame_number > last.frame_number && timestamp > last.timestamp);
}

// ---------------------------------------------------------------- JSON
inline std::string json_escape(const std::string & text)
{
  std::string out;
  out.reserve(text.size() + 2);
  for (unsigned char c : text) {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (c < 0x20) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", c);
          out += buffer;
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  return out;
}

class JsonOut
{
public:
  JsonOut()
  {
    stream_.imbue(std::locale::classic());
    stream_.precision(9);
  }
  JsonOut & raw(const std::string & text)
  {
    stream_ << text;
    return *this;
  }
  JsonOut & str(const std::string & text)
  {
    stream_ << '"' << json_escape(text) << '"';
    return *this;
  }
  JsonOut & key(const std::string & name)
  {
    stream_ << '"' << json_escape(name) << "\":";
    return *this;
  }
  JsonOut & num(double value)
  {
    if (std::isfinite(value)) {
      stream_ << value;
    } else {
      stream_ << "null";
    }
    return *this;
  }
  JsonOut & integer(int64_t value)
  {
    stream_ << value;
    return *this;
  }
  JsonOut & boolean(bool value)
  {
    stream_ << (value ? "true" : "false");
    return *this;
  }
  std::string result() const { return stream_.str(); }

private:
  std::ostringstream stream_;
};

inline void profile_to_json(JsonOut & out, const ProfileDesc & p)
{
  out.raw("{")
      .key("source")
      .str(p.source)
      .raw(",")
      .key("encoding")
      .str(p.encoding)
      .raw(",")
      .key("sdk_format")
      .str(p.sdk_format)
      .raw(",")
      .key("sdk_format_id")
      .integer(p.sdk_format_id)
      .raw(",")
      .key("sdk_stream")
      .integer(p.sdk_stream)
      .raw(",")
      .key("stream_index")
      .integer(p.sdk_stream_index)
      .raw(",")
      .key("width")
      .integer(p.width)
      .raw(",")
      .key("height")
      .integer(p.height)
      .raw(",")
      .key("fps")
      .integer(p.fps)
      .raw(",")
      .key("default")
      .boolean(p.is_default)
      .raw("}");
}

// Builds the capabilities JSON: {"schema":1,"device":{},"sensors":[],"selected":{}, ...}.
// `selected`, `motion_intrinsics`, `derived` may be empty (pre-start discovery).
inline std::string capabilities_json(const DeviceDesc & device,
    const std::vector<ProfileDesc> & profiles,
    const std::vector<SelectedDesc> & selected,
    const std::vector<MotionIntrinsicsDesc> & motion_intrinsics,
    const std::vector<DerivedDesc> & derived,
    double depth_scale,
    const std::vector<CameraCalibration> & extrinsics = {})
{
  JsonOut out;
  out.raw("{")
      .key("schema")
      .integer(1)
      .raw(",")
      .key("device")
      .raw("{")
      .key("name")
      .str(device.name)
      .raw(",")
      .key("serial_number")
      .str(device.serial_number)
      .raw(",")
      .key("firmware_version")
      .str(device.firmware_version)
      .raw(",")
      .key("product_id")
      .str(device.product_id)
      .raw(",")
      .key("usb_type")
      .str(device.usb_type)
      .raw(",")
      .key("physical_port")
      .str(device.physical_port)
      .raw("},");
  out.key("sensors").raw("[");
  std::vector<std::string> sensors;
  for (const auto & p : profiles) {
    if (std::find(sensors.begin(), sensors.end(), p.sensor) == sensors.end()) {
      sensors.push_back(p.sensor);
    }
  }
  for (std::size_t s = 0; s < sensors.size(); ++s) {
    out.raw(s ? "," : "").raw("{").key("name").str(sensors[s]).raw(",").key("profiles").raw("[");
    bool first = true;
    for (const auto & p : profiles) {
      if (p.sensor != sensors[s]) {
        continue;
      }
      out.raw(first ? "" : ",");
      first = false;
      profile_to_json(out, p);
    }
    out.raw("]}");
  }
  out.raw("],").key("selected").raw("[");
  for (std::size_t i = 0; i < selected.size(); ++i) {
    out.raw(i ? "," : "").raw("{").key("name").str(selected[i].name).raw(",").key("profile");
    profile_to_json(out, selected[i].profile);
    out.raw("}");
  }
  out.raw("],").key("depth_scale").num(depth_scale).raw(",").key("derived").raw("[");
  for (std::size_t i = 0; i < derived.size(); ++i) {
    out.raw(i ? "," : "")
        .raw("{")
        .key("name")
        .str(derived[i].name)
        .raw(",")
        .key("derived_from")
        .str(derived[i].derived_from)
        .raw(",")
        .key("kind")
        .str(derived[i].kind)
        .raw(",")
        .key("coordinate_stream")
        .str(derived[i].coordinate_stream)
        .raw("}");
  }
  out.raw("],")
      .key("extrinsics_convention")
      .str("p_to = R * p_from + t; rotation column-major (SDK), translation metres")
      .raw(",")
      .key("extrinsics")
      .raw("[");
  for (std::size_t i = 0; i < extrinsics.size(); ++i) {
    const auto & e = extrinsics[i];
    out.raw(i ? "," : "")
        .raw("{")
        .key("from")
        .str(e.from_stream)
        .raw(",")
        .key("to")
        .str(e.to_stream)
        .raw(",")
        .key("rotation")
        .raw("[");
    for (int k = 0; k < 9; ++k) {
      out.raw(k ? "," : "").num(e.rotation[k]);
    }
    out.raw("],").key("translation").raw("[");
    for (int k = 0; k < 3; ++k) {
      out.raw(k ? "," : "").num(e.translation[k]);
    }
    out.raw("]}");
  }
  out.raw("]");
  if (!motion_intrinsics.empty()) {
    out.raw(",").key("motion_intrinsics").raw("{");
    for (std::size_t i = 0; i < motion_intrinsics.size(); ++i) {
      const auto & m = motion_intrinsics[i];
      out.raw(i ? "," : "").key(m.name).raw("{").key("data").raw("[");
      for (int k = 0; k < 12; ++k) {
        out.raw(k ? "," : "").num(m.data[k]);
      }
      out.raw("],").key("noise_variances").raw("[");
      for (int k = 0; k < 3; ++k) {
        out.raw(k ? "," : "").num(m.noise_variances[k]);
      }
      out.raw("],").key("bias_variances").raw("[");
      for (int k = 0; k < 3; ++k) {
        out.raw(k ? "," : "").num(m.bias_variances[k]);
      }
      out.raw("]}");
    }
    out.raw("}");
  }
  out.raw("}");
  return out.result();
}

// ---------------------------------------------------------------- hardware clocks
// Maps raw hardware-clock timestamps to wall-clock ns with one anchor per independent clock
// (key = SDK sensor index). Each anchor is `arrival - raw` of the first frame of that clock, so
// timestamps within a clock keep exact relative spacing, while different clocks never share an
// offset. The anchor includes the first frame's transport/callback latency and there is no
// drift compensation: it is NOT an exact cross-sensor synchronization.
class HardwareClockAnchors
{
public:
  int64_t to_wall(int clock_key, int64_t raw_ns, int64_t arrival_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto found = offsets_.find(clock_key);
    if (found == offsets_.end()) {
      found = offsets_.emplace(clock_key, arrival_ns - raw_ns).first;
    }
    return raw_ns + found->second;
  }

private:
  std::mutex mutex_;
  std::map<int, int64_t> offsets_;
};

// ---------------------------------------------------------------- point cloud
struct PointCloudLayout
{
  uint32_t point_step;
  uint32_t row_step;
  std::size_t size;       // payload bytes
  std::size_t pool_size;  // payload rounded up to 4 KiB
};

// XYZ: x,y,z float32 (12 bytes). Colored: x,y,z,rgb with rgb a float32 whose bits are
// 0x00RRGGBB (16 bytes). Organized: width x height, row_step = width * point_step.
inline PointCloudLayout pointcloud_layout(uint32_t width, uint32_t height, bool colored)
{
  if (width == 0 || height == 0 || width > 16384 || height > 16384) {
    throw std::invalid_argument("invalid point cloud dimensions");
  }
  PointCloudLayout layout{};
  layout.point_step = colored ? 16 : 12;
  layout.row_step = width * layout.point_step;
  layout.size = static_cast<std::size_t>(layout.row_step) * height;
  layout.pool_size = (layout.size + 4095) / 4096 * 4096;
  // DMA-BUF sizes are carried as int by the consumers.
  if (layout.pool_size > static_cast<std::size_t>(INT_MAX)) {
    throw std::invalid_argument("point cloud exceeds DmaBuffer size limit");
  }
  return layout;
}

struct ColorSource
{
  const uint8_t * data{nullptr};
  uint32_t width{0};
  uint32_t height{0};
  std::size_t stride{0};
  bool bgr{false};
  std::size_t size{0};  // total readable bytes; 0 = not provided (caller guarantees bounds)
};

// Packs `count` points. vertices: 3 floats per point (x,y,z; invalid points are z<=0 or
// non-finite and become NaN). uv: 2 floats per point or nullptr when not colored.
// Invalid points and points whose texture coordinate falls outside the image get rgb 0.
inline void pack_point_cloud(uint8_t * out,
    std::size_t out_size,
    const float * vertices,
    const float * uv,
    std::size_t count,
    const ColorSource * color)
{
  const bool colored = color != nullptr;
  const std::size_t step = colored ? 16 : 12;
  // Division avoids count * step overflow.
  if (!out || !vertices || count > out_size / step || (colored && (!uv || !color->data))) {
    throw std::invalid_argument("invalid point cloud pack arguments");
  }
  if (colored) {
    const std::size_t row_bytes = static_cast<std::size_t>(color->width) * 3;
    if (color->width == 0 || color->height == 0 || color->stride < row_bytes) {
      throw std::invalid_argument("invalid point cloud color layout");
    }
    if (color->size != 0 && (row_bytes > color->size ||
                                (color->height - 1) > (color->size - row_bytes) / color->stride)) {
      throw std::invalid_argument("point cloud color buffer too small");
    }
  }
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (std::size_t i = 0; i < count; ++i) {
    const float x = vertices[3 * i], y = vertices[3 * i + 1], z = vertices[3 * i + 2];
    const bool valid = std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && z > 0.0f;
    float xyz[3] = {valid ? x : nan, valid ? y : nan, valid ? z : nan};
    uint8_t * p = out + i * step;
    std::memcpy(p, xyz, sizeof(xyz));
    if (colored) {
      uint32_t rgb = 0;
      const float u = uv[2 * i], v = uv[2 * i + 1];
      if (valid && std::isfinite(u) && std::isfinite(v) && u >= 0.0f && u <= 1.0f && v >= 0.0f &&
          v <= 1.0f) {
        auto cx = static_cast<uint32_t>(u * static_cast<float>(color->width) + 0.5f);
        auto cy = static_cast<uint32_t>(v * static_cast<float>(color->height) + 0.5f);
        cx = std::min(cx, color->width - 1);
        cy = std::min(cy, color->height - 1);
        const uint8_t * px = color->data + cy * color->stride + cx * 3;
        const uint32_t r = color->bgr ? px[2] : px[0];
        const uint32_t g = px[1];
        const uint32_t b = color->bgr ? px[0] : px[2];
        rgb = (r << 16) | (g << 8) | b;
      }
      std::memcpy(p + 12, &rgb, sizeof(rgb));  // float32 slot carrying packed 0x00RRGGBB bits
    }
  }
}
}  // namespace realsense
}  // namespace qrb_camera
#endif
