// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// Opt-in real RealSense test (never registered with CTest).
//
// Usage: realsense_data_hardware_test SERIAL [SECONDS=8]
//
// Two sequential rounds, each with a fresh CameraNode (destroyed to stop, then restarted):
//   1. XYZ cloud,      filters on, align_to=color
//   2. XYZRGB cloud,   filters on, align_to=depth
// Each round: warm validation, 4-slot cloud pool exhaustion by two adapted consumers,
// staged release, then shutdown with a held cloud. Nothing is saved or uploaded.
// Any failure returns a nonzero exit code.
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <thread>

#include "qrb_ros_camera/camera_node.hpp"

using Image = qrb_ros::transport::type::Image;
using Cloud = qrb_ros::transport::type::PointCloud2;
using StdCloud = sensor_msgs::msg::PointCloud2;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace
{
constexpr uint32_t kWidth = 640, kHeight = 480;
constexpr std::size_t kPool = 4;  // pointcloud_buffer_count

void check(bool ok, const std::string & message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

// The RealSense backend is a plugin loaded by CameraManager (plugin_discovery); the test
// binary and camera_node do not link the SDK.
bool backend_plugin_mapped()
{
  std::ifstream maps("/proc/self/maps");
  std::string line;
  while (std::getline(maps, line)) {
    if (line.find("camera_backend_realsense") != std::string::npos) {
      return true;
    }
  }
  return false;
}

int64_t stamp(const std_msgs::msg::Header & header)
{
  return static_cast<int64_t>(header.stamp.sec) * 1000000000LL + header.stamp.nanosec;
}

uint64_t hash_bytes(const uint8_t * p, std::size_t n)
{
  uint64_t h = 14695981039346656037ULL;
  std::size_t i = 0;
  for (; i + 8 <= n; i += 8) {
    uint64_t w;
    std::memcpy(&w, p + i, 8);
    h = (h ^ w) * 1099511628211ULL;
    h ^= h >> 29;
  }
  for (; i < n; ++i) {
    h = (h ^ p[i]) * 1099511628211ULL;
  }
  return h;
}

// Standard conversion only: uses the transport's temporary borrowed mapping, never the
// shared DmaBuffer's own map().
uint64_t cloud_hash(const Cloud & cloud)
{
  StdCloud standard;
  rclcpp::TypeAdapter<Cloud, StdCloud>::convert_to_ros_message(cloud, standard);
  check(standard.data.size() == static_cast<std::size_t>(standard.row_step) * standard.height,
      "converted cloud size mismatch");
  return hash_bytes(standard.data.data(), standard.data.size());
}

// ----------------------------------------------------------------------------- tiny JSON
struct Json
{
  enum Type
  {
    Null,
    Bool,
    Num,
    Str,
    Arr,
    Obj
  } type{Null};
  bool boolean{false};
  double number{0};
  std::string text;  // string value, or raw number text
  std::vector<Json> array;
  std::map<std::string, Json> object;

  const Json & at(const std::string & key) const
  {
    check(type == Obj, "json: not an object while reading " + key);
    auto found = object.find(key);
    check(found != object.end(), "json: missing key " + key);
    return found->second;
  }
  bool has(const std::string & key) const { return type == Obj && object.count(key); }
  double num() const
  {
    check(type == Num, "json: expected number");
    return number;
  }
  int64_t integer() const
  {
    check(type == Num, "json: expected number");
    return std::strtoll(text.c_str(), nullptr, 10);  // exact for 64-bit nanosecond stamps
  }
  const std::string & str() const
  {
    check(type == Str, "json: expected string");
    return text;
  }
  const std::vector<Json> & arr() const
  {
    check(type == Arr, "json: expected array");
    return array;
  }
};

class JsonParser
{
public:
  explicit JsonParser(const std::string & s) : s_(s) {}
  Json parse()
  {
    Json value = value_at(0);
    skip();
    check(pos_ == s_.size(), "json: trailing data");
    return value;
  }

private:
  const std::string & s_;
  std::size_t pos_{0};
  void skip()
  {
    while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
      ++pos_;
    }
  }
  bool eat(char c)
  {
    skip();
    if (pos_ < s_.size() && s_[pos_] == c) {
      ++pos_;
      return true;
    }
    return false;
  }
  void expect(char c) { check(eat(c), std::string("json: expected '") + c + "'"); }
  std::string string_at()
  {
    expect('"');
    std::string out;
    while (pos_ < s_.size() && s_[pos_] != '"') {
      char c = s_[pos_++];
      if (c == '\\') {
        check(pos_ < s_.size(), "json: bad escape");
        const char e = s_[pos_++];
        if (e == 'u') {
          check(pos_ + 4 <= s_.size(), "json: bad \\u");
          pos_ += 4;
          out += '?';
        } else if (e == 'n') {
          out += '\n';
        } else if (e == 't') {
          out += '\t';
        } else if (e == 'r') {
          out += '\r';
        } else {
          out += e;
        }
      } else {
        out += c;
      }
    }
    check(pos_ < s_.size(), "json: unterminated string");
    ++pos_;
    return out;
  }
  Json value_at(int depth)
  {
    check(depth < 32, "json: too deep");
    skip();
    check(pos_ < s_.size(), "json: unexpected end");
    Json v;
    const char c = s_[pos_];
    if (c == '{') {
      ++pos_;
      v.type = Json::Obj;
      if (!eat('}')) {
        do {
          skip();
          auto key = string_at();
          expect(':');
          v.object[key] = value_at(depth + 1);
        } while (eat(','));
        expect('}');
      }
    } else if (c == '[') {
      ++pos_;
      v.type = Json::Arr;
      if (!eat(']')) {
        do {
          v.array.push_back(value_at(depth + 1));
        } while (eat(','));
        expect(']');
      }
    } else if (c == '"') {
      v.type = Json::Str;
      v.text = string_at();
    } else if (s_.compare(pos_, 4, "true") == 0) {
      v.type = Json::Bool;
      v.boolean = true;
      pos_ += 4;
    } else if (s_.compare(pos_, 5, "false") == 0) {
      v.type = Json::Bool;
      pos_ += 5;
    } else if (s_.compare(pos_, 4, "null") == 0) {
      pos_ += 4;
    } else {
      const std::size_t start = pos_;
      while (pos_ < s_.size() && (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
                                     std::strchr("+-.eE", s_[pos_]))) {
        ++pos_;
      }
      check(pos_ > start, "json: bad token");
      v.type = Json::Num;
      v.text = s_.substr(start, pos_ - start);
      v.number = std::strtod(v.text.c_str(), nullptr);
      check(std::isfinite(v.number), "json: nonfinite number");
    }
    return v;
  }
};

// ----------------------------------------------------------------------------- matching
// Pairs stamps seen on two sides (bounded). Optional tag (frame_id) must agree.
class Link
{
public:
  uint64_t matched{0};
  void left(int64_t t, const std::string & tag = "") { add(l_, r_, t, tag); }
  void right(int64_t t, const std::string & tag = "") { add(r_, l_, t, tag); }

private:
  std::map<int64_t, std::string> l_, r_;
  void add(std::map<int64_t, std::string> & mine,
      std::map<int64_t, std::string> & other,
      int64_t t,
      const std::string & tag)
  {
    auto found = other.find(t);
    if (found != other.end()) {
      check(found->second == tag,
          "paired messages disagree on frame_id: " + found->second + " vs " + tag);
      ++matched;
      other.erase(found);
      return;
    }
    mine[t] = tag;
    while (mine.size() > 128) {
      mine.erase(mine.begin());
    }
  }
};

enum StreamIndex
{
  kColor = 0,
  kDepth = 1,
  kFiltered = 2,
  kAligned = 3
};

struct StreamState
{
  std::string name, encoding, frame_id;
  uint64_t images{0}, infos{0}, sampled{0}, nonzero_samples{0};
  int64_t last_stamp{0};
  sensor_msgs::msg::CameraInfo first_info, last_info;
  bool has_info{false};
  Link info_link;
};

struct RoundConfig
{
  std::string label;
  bool colored;
  std::string align_to;
};

class Round
{
public:
  Round(const RoundConfig & config, const std::string & serial, int seconds)
    : cfg_(config), serial_(serial), seconds_(seconds)
  {
    aligned_name_ = cfg_.align_to == "color" ? "depth_aligned_to_color" : "color_aligned_to_depth";
    const bool to_color = cfg_.align_to == "color";
    auto set = [&](int i, const char * name, const char * encoding, const char * frame) {
      streams_[i].name = name;
      streams_[i].encoding = encoding;
      streams_[i].frame_id = frame;
    };
    set(kColor, "color", "rgb8", "cam0_color_optical_frame");
    set(kDepth, "depth", "16UC1", "cam0_depth_optical_frame");
    set(kFiltered, "depth_filtered", "16UC1", "cam0_depth_optical_frame");
    set(kAligned, aligned_name_.c_str(), to_color ? "16UC1" : "rgb8",
        to_color ? "cam0_color_optical_frame" : "cam0_depth_optical_frame");

    consumer_ = std::make_shared<rclcpp::Node>(
        "d405_data_validation", rclcpp::NodeOptions().use_intra_process_comms(true));
    check(!consumer_->get_clock()->ros_time_is_active(),
        "test requires wall-clock time (no use_sim_time)");
    meta_group_ =
        consumer_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    make_subscriptions();
    meta_executor_.add_callback_group(meta_group_, consumer_->get_node_base_interface());
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(consumer_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, consumer_, false);
    executor_.add_node(consumer_);

    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.parameter_overrides({{"camera_backend", "realsense"}, {"serial_number", serial_},
        {"stream_size", 2}, {"stream_name", std::vector<std::string>{"color", "depth"}},
        {"color.source", "color"}, {"color.format", "rgb8"}, {"depth.source", "depth"},
        {"depth.format", "16UC1"}, {"color.width", static_cast<int>(kWidth)},
        {"color.height", static_cast<int>(kHeight)}, {"color.fps", 30},
        {"depth.width", static_cast<int>(kWidth)}, {"depth.height", static_cast<int>(kHeight)},
        {"depth.fps", 30}, {"buffer_count", 8}, {"queue_depth", 4}, {"publish_metadata", true},
        {"enable_pointcloud", true}, {"pointcloud_color", cfg_.colored}, {"pointcloud_every_n", 1},
        {"pointcloud_buffer_count", static_cast<int>(kPool)}, {"align_to", cfg_.align_to},
        {"depth_spatial_filter", true}, {"depth_temporal_filter", true},
        {"depth_hole_filling", true}});
    options_ = options;
  }

  void run()
  {
    camera_ = std::make_shared<qrb_ros::camera::CameraNode>(options_);
    check(backend_plugin_mapped(), "RealSense backend plugin not loaded through CameraManager");
    executor_.add_node(camera_);
    startup();
    warm();
    hold_sequence();
    shutdown_with_held_cloud();
    teardown_consumers();
  }

private:
  RoundConfig cfg_;
  std::string serial_;
  int seconds_;
  std::string aligned_name_;
  rclcpp::NodeOptions options_;

  // ---- state (declared before subscriptions; camera_ is last so it is destroyed first)
  std::array<StreamState, 4> streams_;
  Link filtered_src_, aligned_src_, cloud_std_src_, cloud_adapted_src_;
  std::array<Link, 2> meta_link_;
  std::array<uint64_t, 2> meta_count_{};
  uint64_t meta_values_seen_{0};
  std::map<std::string, double> scales_;
  std::string device_info_;
  std::map<int64_t, std::vector<uint16_t>> depth_values_;
  std::map<int64_t, StdCloud::ConstSharedPtr> cloud_wait_;

  struct CloudStats
  {
    uint64_t standard{0}, adapted[2]{0, 0}, shared{0}, depth_compared{0};
    uint64_t valid_points{0}, invalid_points{0}, rgb_nonzero{0};
    int64_t last_std_stamp{0}, last_adapted_stamp[2]{0, 0};
  } cloud_;
  struct PairNote
  {
    const void * message[2]{nullptr, nullptr};
    const void * dmabuf[2]{nullptr, nullptr};
    int fd[2]{-1, -1};
  };
  std::map<int64_t, PairNote> pending_;
  std::map<int64_t, uint64_t> std_hash_;  // bounded ring of standard-copy hashes
  bool retaining_{false};
  std::size_t retain_limit_{kPool};
  int64_t retain_after_stamp_{0};
  std::set<int64_t> chosen_;
  std::array<std::map<int64_t, std::shared_ptr<const Cloud>>, 2> held_;

  rclcpp::Node::SharedPtr consumer_;
  rclcpp::CallbackGroup::SharedPtr meta_group_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::executors::SingleThreadedExecutor meta_executor_;
  std::shared_ptr<qrb_ros::camera::CameraNode> camera_;

  // ------------------------------------------------------------------------- helpers
  void spin_for(std::chrono::milliseconds duration)
  {
    const auto deadline = Clock::now() + duration;
    while (Clock::now() < deadline) {
      // Drain both streams' metadata before expensive image/cloud checks, on this same thread.
      meta_executor_.spin_all(5ms);
      executor_.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void spin_until(const std::function<bool()> & done,
      std::chrono::milliseconds timeout,
      const std::string & what)
  {
    const auto deadline = Clock::now() + timeout;
    while (!done()) {
      check(Clock::now() < deadline, "timeout waiting for " + what);
      // Drain both streams' metadata before expensive image/cloud checks, on this same thread.
      meta_executor_.spin_all(5ms);
      executor_.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void say(const std::string & text)
  {
    std::cout << "[" << cfg_.label << "] " << text << std::endl;
  }

  // ------------------------------------------------------------------------- subscriptions
  void make_subscriptions()
  {
    const std::string prefix = "/cam0_";
    for (int i = 0; i < 4; ++i) {
      subscriptions_.push_back(consumer_->create_subscription<Image>(prefix + streams_[i].name, 4,
          [this, i](std::shared_ptr<const Image> image) { on_image(i, *image); }));
      subscriptions_.push_back(consumer_->create_subscription<sensor_msgs::msg::CameraInfo>(
          prefix + streams_[i].name + "_camera_info", 4,
          [this, i](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) { on_info(i, *info); }));
    }
    // Standard PointCloud2 and two adapted consumers on the same topic.
    subscriptions_.push_back(consumer_->create_subscription<StdCloud>(prefix + "points", 4,
        [this](StdCloud::ConstSharedPtr cloud) { on_standard_cloud(cloud); }));
    for (int k = 0; k < 2; ++k) {
      subscriptions_.push_back(consumer_->create_subscription<Cloud>(prefix + "points", 4,
          [this, k](std::shared_ptr<const Cloud> cloud) { on_adapted_cloud(k, cloud); }));
    }
    rclcpp::SubscriptionOptions metadata_options;
    metadata_options.callback_group = meta_group_;
    subscriptions_.push_back(consumer_->create_subscription<std_msgs::msg::String>(
        prefix + "metadata", 128,
        [this](std_msgs::msg::String::ConstSharedPtr message) { on_metadata(message->data); },
        metadata_options));

    rclcpp::SubscriptionOptions latched;
    latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    subscriptions_.push_back(consumer_->create_subscription<std_msgs::msg::String>(
        prefix + "device_info", latched_qos,
        [this](std_msgs::msg::String::ConstSharedPtr message) { device_info_ = message->data; },
        latched));
    for (const auto & name :
        std::vector<std::string>{"depth", "depth_filtered", "depth_aligned_to_color"}) {
      if (name == "depth_aligned_to_color" && cfg_.align_to != "color") {
        continue;
      }
      subscriptions_.push_back(consumer_->create_subscription<std_msgs::msg::Float64>(
          prefix + name + "_depth_scale", latched_qos,
          [this, name](
              std_msgs::msg::Float64::ConstSharedPtr value) { scales_[name] = value->data; },
          latched));
    }
  }

  void on_image(int i, const Image & image)
  {
    auto & s = streams_[i];
    check(image.dmabuf && image.dmabuf->fd() >= 0, s.name + ": missing DMA buffer/fd");
    check(image.width == static_cast<int>(kWidth) && image.height == static_cast<int>(kHeight),
        s.name + ": unexpected image size");
    check(image.encoding == s.encoding,
        s.name + ": encoding " + image.encoding + " != " + s.encoding);
    check(image.header.frame_id == s.frame_id,
        s.name + ": frame_id " + image.header.frame_id + " != " + s.frame_id);
    const auto t = stamp(image.header);
    check(t > 0 && t > s.last_stamp, s.name + ": nonpositive or nonmonotonic stamp");
    s.last_stamp = t;
    ++s.images;
    s.info_link.left(t, image.header.frame_id);
    if (i == kDepth) {
      filtered_src_.left(t);
      cloud_std_src_.left(t);
      cloud_adapted_src_.left(t);
      meta_link_[1].left(t);
      if (cfg_.align_to == "color") {
        aligned_src_.left(t);
      }
    } else if (i == kColor) {
      meta_link_[0].left(t);
      if (cfg_.align_to == "depth") {
        aligned_src_.left(t);
      }
    } else if (i == kFiltered) {
      filtered_src_.right(t);
    } else {
      aligned_src_.right(t);
    }
    if (i == kDepth || (i >= kFiltered && (++s.sampled % 8) == 1)) {
      sensor_msgs::msg::Image standard;
      rclcpp::TypeAdapter<Image, sensor_msgs::msg::Image>::convert_to_ros_message(image, standard);
      check(standard.data.size() == static_cast<std::size_t>(standard.step) * standard.height,
          s.name + ": converted pixel size mismatch");
      if (s.encoding == "16UC1") {
        check(standard.step >= kWidth * 2, s.name + ": short depth step");
        if (i == kDepth) {
          std::vector<uint16_t> values(static_cast<std::size_t>(kWidth) * kHeight);
          for (uint32_t y = 0; y < kHeight; ++y) {
            const uint8_t * row =
                standard.data.data() + static_cast<std::size_t>(y) * standard.step;
            for (uint32_t x = 0; x < kWidth; ++x) {
              values[y * kWidth + x] = static_cast<uint16_t>(row[2 * x] | (row[2 * x + 1] << 8));
            }
          }
          depth_values_[t] = std::move(values);
          while (depth_values_.size() > 8) {
            depth_values_.erase(depth_values_.begin());
          }
          auto waiting = cloud_wait_.find(t);
          if (waiting != cloud_wait_.end()) {
            compare_cloud_to_depth(*waiting->second, depth_values_[t]);
            cloud_wait_.erase(waiting);
          }
        } else {
          for (uint32_t y = 0; y < kHeight; ++y) {
            const uint8_t * row =
                standard.data.data() + static_cast<std::size_t>(y) * standard.step;
            for (uint32_t x = 0; x < 2 * kWidth; ++x) {
              if (row[x]) {
                ++s.nonzero_samples;
                break;
              }
            }
          }
        }
      }
    }
  }

  void on_info(int i, const sensor_msgs::msg::CameraInfo & info)
  {
    auto & s = streams_[i];
    check(info.width == kWidth && info.height == kHeight, s.name + ": CameraInfo size");
    check(std::isfinite(info.k[0]) && info.k[0] > 0 && std::isfinite(info.k[4]) && info.k[4] > 0 &&
              info.k[2] >= 0 && info.k[5] >= 0 && info.k[8] == 1,
        s.name + ": invalid CameraInfo K");
    check(info.header.frame_id == s.frame_id,
        s.name + ": CameraInfo frame_id " + info.header.frame_id);
    if (!s.has_info) {
      s.first_info = info;
      s.has_info = true;
    }
    s.last_info = info;
    ++s.infos;
    s.info_link.right(stamp(info.header), info.header.frame_id);
  }

  void on_metadata(const std::string & text)
  {
    const Json json = JsonParser(text).parse();
    const auto & name = json.at("stream").str();
    check(name == "color" || name == "depth", "metadata for unexpected stream " + name);
    const int index = name == "color" ? 0 : 1;
    check(json.at("frame_number").integer() >= 0, "metadata frame_number");
    check(json.at("arrival_timestamp_ns").integer() > 0, "metadata arrival_timestamp_ns");
    check(!json.at("timestamp_domain").str().empty(), "metadata timestamp_domain");
    const auto & values = json.at("values");
    check(values.type == Json::Obj, "metadata values must be an object");
    for (const auto & value : values.object) {
      check(value.second.type == Json::Num, "metadata value not numeric: " + value.first);
    }
    meta_values_seen_ += values.object.size();
    ++meta_count_[index];
    meta_link_[index].right(json.at("timestamp_ns").integer());
  }

  // ------------------------------------------------------------------------- clouds
  void on_standard_cloud(const StdCloud::ConstSharedPtr & cloud)
  {
    const auto t = stamp(cloud->header);
    check(t > 0 && t > cloud_.last_std_stamp, "standard cloud: nonpositive or nonmonotonic stamp");
    cloud_.last_std_stamp = t;
    ++cloud_.standard;
    validate_standard_layout(*cloud);
    scan_points(*cloud);
    cloud_std_src_.right(t);
    std_hash_[t] = hash_bytes(cloud->data.data(), cloud->data.size());
    while (std_hash_.size() > 64) {
      std_hash_.erase(std_hash_.begin());
    }
    auto depth = depth_values_.find(t);
    if (depth != depth_values_.end()) {
      compare_cloud_to_depth(*cloud, depth->second);
    } else {
      cloud_wait_[t] = cloud;
      while (cloud_wait_.size() > 4) {
        cloud_wait_.erase(cloud_wait_.begin());
      }
    }
  }

  void validate_standard_layout(const StdCloud & c)
  {
    check(c.header.frame_id == "cam0_depth_optical_frame", "cloud frame_id " + c.header.frame_id);
    check(c.width == kWidth && c.height == kHeight, "cloud is not organized at depth size");
    const uint32_t step = cfg_.colored ? 16 : 12;
    check(c.point_step == step && c.row_step == kWidth * step, "cloud point/row step");
    check(c.data.size() == static_cast<std::size_t>(c.row_step) * c.height, "cloud data size");
    check(!c.is_bigendian && !c.is_dense, "cloud endianness/is_dense (NaNs are possible)");
    const std::size_t fields = cfg_.colored ? 4 : 3;
    check(c.fields.size() == fields, "cloud field count");
    const char * names[] = {"x", "y", "z", "rgb"};
    for (std::size_t i = 0; i < fields; ++i) {
      check(c.fields[i].name == names[i] && c.fields[i].offset == 4 * i &&
                c.fields[i].datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                c.fields[i].count == 1,
          std::string("cloud field layout ") + names[i]);
    }
  }

  // Every point is either finite with z > 0, or all-NaN with rgb 0 (colored).
  void scan_points(const StdCloud & c)
  {
    const std::size_t n = static_cast<std::size_t>(kWidth) * kHeight;
    const std::size_t step = c.point_step;
    uint64_t valid = 0, invalid = 0, rgb_nonzero = 0;
    for (std::size_t i = 0; i < n; ++i) {
      float v[3];
      std::memcpy(v, c.data.data() + i * step, sizeof(v));
      uint32_t rgb = 0;
      if (cfg_.colored) {
        std::memcpy(&rgb, c.data.data() + i * step + 12, 4);
      }
      const bool all_nan = std::isnan(v[0]) && std::isnan(v[1]) && std::isnan(v[2]);
      if (all_nan) {
        ++invalid;
        check(rgb == 0, "invalid point has nonzero rgb");
      } else {
        check(std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) && v[2] > 0.0f,
            "point is neither fully finite with z>0 nor all-NaN");
        check(std::fabs(v[0]) < 100.0f && std::fabs(v[1]) < 100.0f && v[2] < 100.0f,
            "implausible point coordinate");
        ++valid;
        if (cfg_.colored) {
          check((rgb & 0xFF000000u) == 0, "rgb high byte must be zero");
          if (rgb) {
            ++rgb_nonzero;
          }
        }
      }
    }
    cloud_.valid_points += valid;
    cloud_.invalid_points += invalid;
    cloud_.rgb_nonzero += rgb_nonzero;
  }

  void compare_cloud_to_depth(const StdCloud & c, const std::vector<uint16_t> & depth)
  {
    const auto found = scales_.find("depth");
    const double scale = found == scales_.end() ? 0.0 : found->second;
    const std::size_t n = depth.size();
    for (std::size_t i = 0; i < n; ++i) {
      float v[3];
      std::memcpy(v, c.data.data() + i * c.point_step, sizeof(v));
      const bool invalid = std::isnan(v[2]);
      check((depth[i] == 0) == invalid,
          "cloud invalid points differ from raw depth zero pixels: stamp=" +
              std::to_string(stamp(c.header)) + " pixel=" + std::to_string(i) +
              " raw=" + std::to_string(depth[i]) + " z=" + std::to_string(v[2]));
      if (!invalid && scale > 0) {
        const double expected = depth[i] * scale;
        check(std::fabs(v[2] - expected) <= 1e-4 + 2e-3 * expected, "cloud z != raw depth * scale");
      }
    }
    ++cloud_.depth_compared;
  }

  void on_adapted_cloud(int k, const std::shared_ptr<const Cloud> & cloud)
  {
    check(cloud && cloud->data_fd && cloud->data_fd->fd() >= 0, "adapted cloud missing DMA buffer");
    check(cloud->width == kWidth && cloud->height == kHeight &&
              cloud->point_step == (cfg_.colored ? 16u : 12u) &&
              cloud->row_step == kWidth * cloud->point_step &&
              cloud->data_fd->size() >= static_cast<int>(cloud->row_step * cloud->height),
        "adapted cloud layout");
    check(cloud->header.frame_id == "cam0_depth_optical_frame", "adapted cloud frame_id");
    const auto t = stamp(cloud->header);
    check(t > 0 && t > cloud_.last_adapted_stamp[k], "adapted cloud nonmonotonic stamp");
    cloud_.last_adapted_stamp[k] = t;
    ++cloud_.adapted[k];
    if (k == 0) {
      cloud_adapted_src_.right(t);
    }

    // Ownership identity: both adapted consumers must see the same message and DmaBuffer.
    auto & note = pending_[t];
    note.message[k] = cloud.get();
    note.dmabuf[k] = cloud->data_fd.get();
    note.fd[k] = cloud->data_fd->fd();
    if (note.message[0] && note.message[1]) {
      check(note.message[0] == note.message[1], "adapted consumers got different cloud objects");
      check(note.dmabuf[0] == note.dmabuf[1] && note.fd[0] == note.fd[1],
          "adapted consumers did not share DmaBuffer/fd");
      ++cloud_.shared;
      pending_.erase(t);
    }
    check(pending_.size() < 32, "unpaired adapted clouds accumulating");

    if (retaining_) {
      if (t > retain_after_stamp_ && !chosen_.count(t) && chosen_.size() < retain_limit_) {
        chosen_.insert(t);
      }
      if (chosen_.count(t)) {
        held_[k][t] = cloud;
      }
    }
  }

  // ------------------------------------------------------------------------- stages
  void startup()
  {
    spin_until(
        [&] {
          return streams_[kColor].images && streams_[kDepth].images && streams_[kFiltered].images &&
                 streams_[kAligned].images && cloud_.adapted[0] && cloud_.adapted[1] &&
                 cloud_.standard && !device_info_.empty() && meta_count_[0] && meta_count_[1];
        },
        20s, "first frames/clouds/device_info/metadata");
  }

  void warm()
  {
    const auto warm_seconds = std::max(3, seconds_ / 2);
    const auto start = Clock::now();
    const auto c0 = streams_[kColor].images, d0 = streams_[kDepth].images;
    const auto cl0 = cloud_.standard;
    spin_for(std::chrono::seconds(warm_seconds));
    const double span = std::chrono::duration<double>(Clock::now() - start).count();
    auto rate = [&](uint64_t now, uint64_t before) {
      return static_cast<double>(now - before) / span;
    };
    check(rate(streams_[kColor].images, c0) >= 8 && rate(streams_[kDepth].images, d0) >= 8,
        "raw image rate below 8 Hz");
    check(rate(cloud_.standard, cl0) >= 2, "cloud rate below 2 Hz");
    for (int i = 0; i < 4; ++i) {
      const auto & s = streams_[i];
      check(s.info_link.matched >= static_cast<uint64_t>(warm_seconds),
          s.name + ": too few image/info pairs");
      check(s.has_info, s.name + ": no CameraInfo");
    }
    check(filtered_src_.matched >= 3 && aligned_src_.matched >= 3,
        "derived stamps do not coordinate with their raw source stamps");
    check(cloud_std_src_.matched >= 3 && cloud_adapted_src_.matched >= 3,
        "cloud stamps do not coordinate with raw depth stamps");
    const auto metadata_counts = "color=" + std::to_string(meta_link_[0].matched) + "/" +
                                 std::to_string(streams_[kColor].images) +
                                 " depth=" + std::to_string(meta_link_[1].matched) + "/" +
                                 std::to_string(streams_[kDepth].images) +
                                 " received=" + std::to_string(meta_count_[0]) + "/" +
                                 std::to_string(meta_count_[1]);
    say("metadata exact-stamp pairs: " + metadata_counts);
    check(meta_link_[0].matched >= 3 && meta_link_[1].matched >= 3,
        "metadata timestamp_ns does not coordinate with raw image stamps: " + metadata_counts);
    check(meta_values_seen_ > 0, "metadata contained no values");
    check(cloud_.shared >= 3, "adapted consumers did not share clouds");
    check(cloud_.adapted[0] >= cloud_.shared && cloud_.adapted[1] >= cloud_.shared,
        "adapted consumer counts inconsistent");
    check(cloud_.depth_compared >= 3, "too few clouds compared against raw depth pixels");
    check(cloud_.valid_points > 0, "no valid points observed (scene beyond the depth range?)");
    if (cfg_.colored) {
      check(cloud_.rgb_nonzero > 0, "colored cloud has no nonzero rgb");
    }
    check(streams_[kFiltered].nonzero_samples > 0, "filtered depth always empty");
    if (cfg_.align_to == "color") {
      check(streams_[kAligned].nonzero_samples > 0, "aligned depth always empty");
    }
    check_intrinsics_and_scale();
    check_device_info_and_tf();
    say("warm PASS: color=" + std::to_string(streams_[kColor].images) +
        " depth=" + std::to_string(streams_[kDepth].images) +
        " filtered=" + std::to_string(streams_[kFiltered].images) + " " + aligned_name_ + "=" +
        std::to_string(streams_[kAligned].images) + " clouds=" + std::to_string(cloud_.standard) +
        " shared_pairs=" + std::to_string(cloud_.shared) +
        " depth_compared=" + std::to_string(cloud_.depth_compared) +
        " valid_pts=" + std::to_string(cloud_.valid_points) +
        " invalid_pts=" + std::to_string(cloud_.invalid_points));
    if (cloud_.invalid_points == 0) {
      say("note: no invalid points seen; invalid-point path only partly exercised");
    }
  }

  static void same_intrinsics(const sensor_msgs::msg::CameraInfo & a,
      const sensor_msgs::msg::CameraInfo & b,
      const std::string & what)
  {
    check(a.width == b.width && a.height == b.height && a.k == b.k &&
              a.distortion_model == b.distortion_model && a.d == b.d,
        what);
  }

  void check_intrinsics_and_scale()
  {
    // Raw streams stay native: intrinsics never change, and never take derived coordinates.
    for (int i : {kColor, kDepth}) {
      same_intrinsics(streams_[i].first_info, streams_[i].last_info,
          streams_[i].name + ": raw CameraInfo changed");
    }
    same_intrinsics(streams_[kFiltered].last_info, streams_[kDepth].last_info,
        "filtered depth CameraInfo != raw depth");
    const int target = cfg_.align_to == "color" ? kColor : kDepth;
    same_intrinsics(streams_[kAligned].last_info, streams_[target].last_info,
        aligned_name_ + " CameraInfo != raw " + streams_[target].name + " intrinsics");
    check(scales_.count("depth") && scales_.count("depth_filtered"), "missing depth scale topics");
    const double scale = scales_["depth"];
    check(std::isfinite(scale) && scale > 0 && scale < 1, "invalid depth scale");
    check(scales_["depth_filtered"] == scale, "filtered depth scale differs");
    if (cfg_.align_to == "color") {
      check(scales_.count("depth_aligned_to_color") && scales_["depth_aligned_to_color"] == scale,
          "aligned depth scale differs");
    }
  }

  void check_device_info_and_tf()
  {
    const Json info = JsonParser(device_info_).parse();
    check(info.at("schema").integer() == 1, "device_info schema");
    check(info.at("device").at("serial_number").str() == serial_, "device_info serial mismatch");
    std::set<std::string> selected;
    for (const auto & item : info.at("selected").arr()) {
      selected.insert(item.at("name").str());
      check(item.at("profile").at("width").integer() == static_cast<int64_t>(kWidth) &&
                item.at("profile").at("height").integer() == static_cast<int64_t>(kHeight),
          "device_info selected profile size");
    }
    check(selected.count("color") && selected.count("depth"), "device_info selected streams");
    check(std::fabs(info.at("depth_scale").num() - scales_["depth"]) <= 1e-4 * scales_["depth"],
        "device_info depth_scale != depth_scale topic");
    bool saw_filtered = false, saw_aligned = false;
    for (const auto & item : info.at("derived").arr()) {
      const auto & name = item.at("name").str();
      if (name == "depth_filtered") {
        saw_filtered =
            item.at("kind").str() == "filtered" && item.at("coordinate_stream").str() == "depth";
      } else if (name == aligned_name_) {
        const bool to_color = cfg_.align_to == "color";
        saw_aligned = item.at("kind").str() == "aligned" &&
                      item.at("derived_from").str() == (to_color ? "depth" : "color") &&
                      item.at("coordinate_stream").str() == (to_color ? "color" : "depth");
      }
    }
    check(saw_filtered && saw_aligned, "device_info derived entries missing/wrong");

    struct Ext
    {
      double r[9];
      double t[3];
    };
    std::map<std::string, Ext> ext;
    for (const auto & item : info.at("extrinsics").arr()) {
      Ext e{};
      const auto & r = item.at("rotation").arr();
      const auto & t = item.at("translation").arr();
      check(r.size() == 9 && t.size() == 3, "extrinsics rotation/translation size");
      for (int i = 0; i < 9; ++i) {
        e.r[i] = r[i].num();
      }
      for (int i = 0; i < 3; ++i) {
        e.t[i] = t[i].num();
      }
      ext[item.at("from").str() + ">" + item.at("to").str()] = e;
    }
    check(ext.count("color>depth") && ext.count("depth>color"),
        "device_info lacks color<->depth extrinsics");
    for (const auto & entry : ext) {
      const auto & e = entry.second;
      for (int i = 0; i < 3; ++i) {  // columns orthonormal (column-major storage)
        for (int j = 0; j < 3; ++j) {
          double dot = 0;
          for (int k = 0; k < 3; ++k) {
            dot += e.r[i * 3 + k] * e.r[j * 3 + k];
          }
          check(std::fabs(dot - (i == j ? 1.0 : 0.0)) < 2e-3, "extrinsic rotation not orthonormal");
        }
      }
      const double det = e.r[0] * (e.r[4] * e.r[8] - e.r[7] * e.r[5]) -
                         e.r[3] * (e.r[1] * e.r[8] - e.r[7] * e.r[2]) +
                         e.r[6] * (e.r[1] * e.r[5] - e.r[4] * e.r[2]);
      check(std::fabs(det - 1.0) < 2e-3, "extrinsic rotation determinant != 1");
      check(std::sqrt(e.t[0] * e.t[0] + e.t[1] * e.t[1] + e.t[2] * e.t[2]) < 0.5,
          "implausible extrinsic translation (> 0.5 m)");
    }
    {  // inverse consistency: R_ba = R_ab^T, t_ba = -R_ab^T t_ab
      const auto & ab = ext["color>depth"];
      const auto & ba = ext["depth>color"];
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
          check(std::fabs(ba.r[col * 3 + row] - ab.r[row * 3 + col]) < 2e-3,
              "inverse extrinsic rotation");
        }
      }
      for (int row = 0; row < 3; ++row) {
        double t = 0;
        for (int col = 0; col < 3; ++col) {
          t -= ab.r[row * 3 + col] * ab.t[col];
        }
        // R_ab column-major element (r=col, c=row) = r[row*3+col]; this is R^T[row][col].
        check(std::fabs(t - ba.t[row]) < 2e-3, "inverse extrinsic translation");
      }
    }

    // Static TF: depth optical frame is the reference; child is color (SDK color->depth).
    spin_until(
        [&] {
          return tf_buffer_->canTransform(
              "cam0_depth_optical_frame", "cam0_color_optical_frame", tf2::TimePointZero);
        },
        5s, "static TF depth<-color");
    const auto tf = tf_buffer_->lookupTransform(
        "cam0_depth_optical_frame", "cam0_color_optical_frame", tf2::TimePointZero);
    const auto & e = ext["color>depth"];
    const auto & q = tf.transform.rotation;
    const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    check(std::fabs(qn - 1.0) < 1e-3, "TF quaternion not normalized");
    const double m[3][3] = {
        {1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)},
        {2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)},
        {2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w),
            1 - 2 * (q.x * q.x + q.y * q.y)}};
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        check(std::fabs(m[row][col] - e.r[col * 3 + row]) < 3e-3,
            "TF rotation != device_info extrinsic");
      }
    }
    check(std::fabs(tf.transform.translation.x - e.t[0]) < 1e-4 &&
              std::fabs(tf.transform.translation.y - e.t[1]) < 1e-4 &&
              std::fabs(tf.transform.translation.z - e.t[2]) < 1e-4,
        "TF translation != device_info extrinsic");
  }

  struct Counts
  {
    uint64_t cloud_std, cloud_a, cloud_b, color, depth, filtered, aligned, meta_color, meta_depth;
  };
  Counts counts() const
  {
    return {cloud_.standard, cloud_.adapted[0], cloud_.adapted[1], streams_[kColor].images,
        streams_[kDepth].images, streams_[kFiltered].images, streams_[kAligned].images,
        meta_count_[0], meta_count_[1]};
  }

  void expect_no_cloud_but_flow(const Counts & before,
      double observe_seconds,
      const std::string & stage)
  {
    const auto now = counts();
    check(now.cloud_std == before.cloud_std && now.cloud_a == before.cloud_a &&
              now.cloud_b == before.cloud_b,
        stage + ": a cloud was published/reused while the pool was held");
    const double floor = 3 * observe_seconds;
    check(now.color - before.color >= floor && now.depth - before.depth >= floor,
        stage + ": raw images did not continue");
    check(
        now.meta_color - before.meta_color >= floor && now.meta_depth - before.meta_depth >= floor,
        stage + ": metadata did not continue");
    check(now.filtered > before.filtered && now.aligned > before.aligned,
        stage + ": derived images did not continue");
  }

  std::map<int64_t, uint64_t> held_hashes_;
  std::map<int64_t, int> held_fds_;

  void verify_held(std::size_t consumer, const std::string & stage)
  {
    for (const auto & item : held_[consumer]) {
      check(fcntl(item.second->data_fd->fd(), F_GETFD) != -1, stage + ": held fd closed");
      check(item.second->data_fd->fd() == held_fds_[item.first], stage + ": held fd changed");
      check(cloud_hash(*item.second) == held_hashes_[item.first],
          stage + ": held cloud pixels changed");
    }
  }

  void retain(std::size_t limit, const std::string & what)
  {
    chosen_.clear();
    held_[0].clear();
    held_[1].clear();
    held_hashes_.clear();
    held_fds_.clear();
    retain_limit_ = limit;
    retain_after_stamp_ = std::max(cloud_.last_adapted_stamp[0], cloud_.last_adapted_stamp[1]);
    retaining_ = true;
    spin_until([&] { return held_[0].size() == limit && held_[1].size() == limit; }, 10s, what);
    retaining_ = false;
    check(chosen_.size() == limit, "retained more clouds than requested");
    for (const auto & item : held_[0]) {
      const auto & other = held_[1].at(item.first);
      check(item.second == other && item.second->data_fd == other->data_fd,
          "adapted consumers hold different cloud/DmaBuffer objects");
      held_fds_[item.first] = item.second->data_fd->fd();
      held_hashes_[item.first] = cloud_hash(*item.second);
      check(held_hashes_[item.first] == cloud_hash(*other), "consumer hashes diverged");
    }
    // The standard copy of a retained stamp can arrive after its adapted copies; wait for one
    // before comparing.
    spin_until(
        [&] {
          for (const auto & item : held_hashes_) {
            if (std_hash_.count(item.first)) {
              return true;
            }
          }
          return false;
        },
        10s, what + ": standard copy of a retained cloud");
    // Standard copies of the same clouds carry identical bytes (at least one must have been seen).
    std::size_t compared = 0;
    for (const auto & item : held_hashes_) {
      auto found = std_hash_.find(item.first);
      if (found == std_hash_.end()) {
        continue;
      }
      check(found->second == item.second, "standard cloud bytes != adapted cloud bytes");
      ++compared;
    }
    check(compared >= 1, "no standard/adapted cloud byte comparison possible");
    say("retained " + std::to_string(limit) +
        " clouds (std/adapted byte matches=" + std::to_string(compared) + ")");
  }

  void hold_sequence()
  {
    const auto observe =
        std::max<std::chrono::milliseconds>(1000ms, std::chrono::milliseconds(seconds_ * 125));
    const double observe_s = std::chrono::duration<double>(observe).count();

    // 1. Hold the whole independent 4-slot pool with both consumers.
    retain(kPool, "both adapted consumers to retain all 4 pool clouds");
    spin_for(500ms);  // let anything already queued drain
    auto before = counts();
    spin_for(observe);
    expect_no_cloud_but_flow(before, observe_s, "full pool");
    verify_held(0, "full pool A");
    verify_held(1, "full pool B");
    say("full-pool PASS: no cloud while held, raw/metadata/derived continued, hashes stable");

    // 2. Release the non-final consumer: leases still owned by A, so no reuse.
    held_[1].clear();
    before = counts();
    spin_for(observe);
    expect_no_cloud_but_flow(before, observe_s, "nonfinal release");
    verify_held(0, "nonfinal release A");
    say("nonfinal-release PASS: no reuse, remaining consumer pixels unchanged");

    // 3. Final release: pool recovers and clouds resume with newer stamps.
    const int64_t newest_held = held_[0].empty() ? 0 : held_[0].rbegin()->first;
    held_[0].clear();
    spin_until(
        [&] {
          return cloud_.standard >= before.cloud_std + 3 &&
                 cloud_.adapted[0] >= before.cloud_a + 3 && cloud_.adapted[1] >= before.cloud_b + 3;
        },
        10s, "cloud resume after final release");
    check(cloud_.last_std_stamp > newest_held && cloud_.last_adapted_stamp[0] > newest_held,
        "resumed cloud is not newer than the held ones");
    say("final-release PASS: clouds resumed on standard and both adapted consumers");
  }

  // The held cloud's dmabuf fd is closed, or the fd number now names something else.
  static bool dmabuf_released(int fd, const struct stat & original)
  {
    struct stat now{};
    return fcntl(fd, F_GETFD) == -1 || fstat(fd, &now) != 0 || now.st_ino != original.st_ino ||
           now.st_dev != original.st_dev;
  }

  // Work still queued on the consumer executors can hold the last lease, and the fd closes only
  // when that work runs. Spin both executors until the fd is released; the bound keeps a real leak
  // failing.
  std::chrono::milliseconds drain_until_dmabuf_released(int fd, const struct stat & original)
  {
    const auto start = Clock::now();
    const auto deadline = start + 5s;
    while (Clock::now() < deadline && !dmabuf_released(fd, original)) {
      meta_executor_.spin_all(5ms);
      executor_.spin_some();
      std::this_thread::sleep_for(2ms);
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start);
  }

  void shutdown_with_held_cloud()
  {
    retain(1, "one held cloud for shutdown test");
    const int64_t t = held_[0].begin()->first;
    auto cloud_a = held_[0].begin()->second;
    auto cloud_b = held_[1].at(t);
    const int fd = cloud_a->data_fd->fd();
    const uint64_t hash = held_hashes_[t];
    struct stat original{};
    check(fstat(fd, &original) == 0, "fstat on held dmabuf");
    held_[0].clear();
    held_[1].clear();
    const std::weak_ptr<const Cloud> weak = cloud_a;

    // Node deletion is the stop mechanism (as in the image IPC test): destructor stops + joins.
    executor_.remove_node(camera_);
    camera_.reset();
    spin_for(200ms);
    std::cout << "backend_plugin_mapped_after_destroy=" << backend_plugin_mapped() << '\n'
              << std::flush;
    check(fcntl(fd, F_GETFD) != -1, "camera shutdown invalidated held cloud fd");
    check(cloud_hash(*cloud_a) == hash, "camera shutdown changed held cloud pixels");
    cloud_b.reset();
    check(fcntl(fd, F_GETFD) != -1 && cloud_hash(*cloud_a) == hash,
        "fd/pixels lost after releasing nonfinal consumer post-shutdown");
    cloud_a.reset();
    check(weak.expired(), "something else still references the held cloud");
    const auto drained = drain_until_dmabuf_released(fd, original);
    say("dmabuf drain: fd released after " + std::to_string(drained.count()) +
        " ms (0 = already released)");
    check(dmabuf_released(fd, original), "final release did not close the cloud dmabuf fd");
    say("shutdown PASS: held cloud fd/pixels survived node deletion; final release closed fd");
  }

  void teardown_consumers()
  {
    held_[0].clear();
    held_[1].clear();
    meta_executor_.remove_callback_group(meta_group_);
    executor_.remove_node(consumer_);
    tf_listener_.reset();
    tf_buffer_.reset();
    subscriptions_.clear();
    meta_group_.reset();
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 3) {
    std::cerr << "Usage: realsense_data_hardware_test SERIAL [SECONDS=8]\n";
    return 1;
  }
  int status = 0;
  try {
    const std::string serial = argv[1];
    const int seconds = argc == 3 ? std::stoi(argv[2]) : 8;
    check(!serial.empty() && seconds >= 6 && seconds <= 120, "invalid serial or seconds (6..120)");
    rclcpp::init(argc, argv);
    const std::vector<RoundConfig> rounds{
        {"xyz+align_color", false, "color"}, {"xyzrgb+align_depth", true, "depth"}};
    for (const auto & round : rounds) {
      {
        Round instance(round, serial, seconds);
        instance.run();
      }  // everything (including the camera) destroyed before the next round
      std::this_thread::sleep_for(2s);
    }
    std::cout << "PASS: RealSense data outputs, shared cloud ownership, pool hold/release, "
                 "restart\n";
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    status = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
