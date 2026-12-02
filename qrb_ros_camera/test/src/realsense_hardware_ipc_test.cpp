// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <dirent.h>
#include <fcntl.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <thread>

#include "qrb_ros_camera/camera_node.hpp"

using Image = qrb_ros::transport::type::Image;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

int64_t stamp(const std_msgs::msg::Header & header)
{
  return static_cast<int64_t>(header.stamp.sec) * 1000000000LL + header.stamp.nanosec;
}

uint64_t pixel_hash(const Image & image)
{
  sensor_msgs::msg::Image standard;
  rclcpp::TypeAdapter<Image, sensor_msgs::msg::Image>::convert_to_ros_message(image, standard);
  check(standard.data.size() == static_cast<std::size_t>(standard.step) * standard.height,
      "invalid converted pixel size");
  uint64_t hash = 14695981039346656037ULL;
  for (auto byte : standard.data) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  return hash;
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

std::pair<long, int> resources()
{
  long rss = 0;
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmRSS:", 0) == 0) {
      rss = std::stol(line.substr(6));
    }
  }
  int fds = 0;
  auto * directory = opendir("/proc/self/fd");
  check(directory != nullptr, "cannot inspect process fds");
  while (auto * entry = readdir(directory)) {
    if (entry->d_name[0] != '.') {
      ++fds;
    }
  }
  closedir(directory);
  return {rss, fds - 1};
}

struct Pair
{
  std::array<std::shared_ptr<const Image>, 2> image;
};

struct Stream
{
  std::array<uint64_t, 2> counts{};
  uint64_t shared{0}, info_matches{0}, gaps{0};
  int64_t first_stamp{0}, last_stamp{0};
  std::map<int64_t, Pair> pending;
  std::map<int64_t, std::string> image_headers, info_headers;
  std::array<std::vector<std::shared_ptr<const Image>>, 2> retained;
  std::vector<uint64_t> hashes;
};

void run_cycle(const std::string & serial, int seconds, int cycle)
{
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.parameter_overrides(
      {{"camera_backend", "realsense"}, {"serial_number", serial}, {"stream_size", 2},
          {"stream_name", std::vector<std::string>{"color", "depth"}}, {"color.source", "color"},
          {"color.format", "rgb8"}, {"depth.source", "depth"}, {"depth.format", "16UC1"},
          {"color.width", 640}, {"color.height", 480}, {"color.fps", 30}, {"depth.width", 640},
          {"depth.height", 480}, {"depth.fps", 30}, {"buffer_count", 8}, {"queue_depth", 4}});
  auto consumer = std::make_shared<rclcpp::Node>(
      "d405_ipc_validation", rclcpp::NodeOptions().use_intra_process_comms(true));
  std::array<Stream, 2> streams;
  bool retaining = false;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> image_subscriptions;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> info_subscriptions;
  auto match_info = [&](Stream & stream, int64_t time) {
    auto image = stream.image_headers.find(time), info = stream.info_headers.find(time);
    if (image != stream.image_headers.end() && info != stream.info_headers.end()) {
      check(image->second == info->second, "image/info frame_id mismatch");
      ++stream.info_matches;
      stream.image_headers.erase(image);
      stream.info_headers.erase(info);
    }
    while (stream.image_headers.size() > 120) {
      stream.image_headers.erase(stream.image_headers.begin());
    }
    while (stream.info_headers.size() > 120) {
      stream.info_headers.erase(stream.info_headers.begin());
    }
  };
  for (int i = 0; i < 2; ++i) {
    const std::string name = i == 0 ? "color" : "depth";
    for (int subscriber = 0; subscriber < 2; ++subscriber) {
      image_subscriptions.push_back(consumer->create_subscription<Image>(
          "/cam0_" + name, 4, [&, i, subscriber, name](std::shared_ptr<const Image> image) {
            auto & stream = streams[i];
            check(image->dmabuf && image->dmabuf->fd() >= 0, "missing DMA buffer/fd");
            check(image->width == 640 && image->height == 480 &&
                      image->encoding == (i == 0 ? "rgb8" : "16UC1"),
                "invalid IPC dimensions/encoding");
            check(image->header.frame_id == "cam0_" + name + "_optical_frame",
                "invalid IPC frame_id");
            const auto time = stamp(image->header);
            check(time > 0, "invalid IPC timestamp");
            ++stream.counts[subscriber];
            if (subscriber == 0) {
              check(time > stream.last_stamp, "nonmonotonic IPC timestamp");
              if (!stream.first_stamp) {
                stream.first_stamp = time;
              }
              if (stream.last_stamp && time - stream.last_stamp > 50000000) {
                ++stream.gaps;
              }
              stream.last_stamp = time;
              stream.image_headers[time] = image->header.frame_id;
              match_info(stream, time);
            }
            auto & pair = stream.pending[time];
            pair.image[subscriber] = image;
            if (pair.image[0] && pair.image[1]) {
              check(pair.image[0]->dmabuf == pair.image[1]->dmabuf &&
                        pair.image[0]->dmabuf->fd() == pair.image[1]->dmabuf->fd(),
                  "two IPC consumers did not share original DmaBuffer");
              ++stream.shared;
              stream.pending.erase(time);
            }
            check(stream.pending.size() < 120, "unmatched IPC subscribers accumulating");
            if (retaining && stream.retained[subscriber].size() < 8) {
              stream.retained[subscriber].push_back(image);
              if (subscriber == 0) {
                stream.hashes.push_back(pixel_hash(*image));
              }
            }
          }));
    }
    info_subscriptions.push_back(consumer->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/cam0_" + name + "_camera_info", 4,
        [&, i](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
          check(info->width == 640 && info->height == 480 && std::isfinite(info->k[0]) &&
                    info->k[0] > 0 && info->k[4] > 0 && info->k[8] == 1,
              "invalid actual CameraInfo");
          streams[i].info_headers[stamp(info->header)] = info->header.frame_id;
          match_info(streams[i], stamp(info->header));
        }));
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(consumer);
  auto camera = std::make_shared<qrb_ros::camera::CameraNode>(options);
  check(backend_plugin_mapped(), "RealSense backend plugin not loaded through CameraManager");
  executor.add_node(camera);
  auto spin_for = [&](auto duration) {
    const auto deadline = Clock::now() + duration;
    while (Clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    }
  };
  spin_for(3s);
  check(streams[0].shared > 30 && streams[1].shared > 30, "no dual-stream actual IPC sharing");
  retaining = true;
  spin_for(2s);
  for (const auto & stream : streams) {
    check(stream.retained[0].size() == 8 && stream.retained[1].size() == 8,
        "did not retain all eight buffers per stream");
    for (std::size_t i = 0; i < 8; ++i) {
      check(stream.retained[0][i]->dmabuf == stream.retained[1][i]->dmabuf,
          "retained consumers diverged");
    }
  }
  const auto frozen_color = streams[0].counts, frozen_depth = streams[1].counts;
  spin_for(1s);
  check(streams[0].counts == frozen_color && streams[1].counts == frozen_depth,
      "pool reused a retained buffer under exhaustion");
  for (auto & stream : streams) {
    stream.retained[0].clear();
  }
  spin_for(1s);
  check(streams[0].counts == frozen_color && streams[1].counts == frozen_depth,
      "pool reused buffer while second slow consumer retained it");
  for (auto & stream : streams) {
    for (std::size_t i = 0; i < 8; ++i) {
      check(pixel_hash(*stream.retained[1][i]) == stream.hashes[i],
          "slow consumer pixels overwritten");
    }
    stream.retained[1].clear();
    stream.hashes.clear();
  }
  retaining = false;
  spin_for(2s);
  check(streams[0].counts[0] > frozen_color[0] + 20 && streams[1].counts[0] > frozen_depth[0] + 20,
      "stream did not resume after lease release");
  std::cout << "cycle=" << cycle
            << " PASS: same DmaBuffer/fd, eight-buffer exhaustion, "
               "second slow consumer stability, release/resume\n"
            << std::flush;

  const auto started = Clock::now();
  auto next_report = started;
  for (auto & stream : streams) {
    stream.first_stamp = stream.last_stamp = 0;
    stream.counts = {};
    stream.gaps = stream.shared = stream.info_matches = 0;
  }
  while (Clock::now() - started < std::chrono::seconds(seconds)) {
    executor.spin_some();
    if (Clock::now() >= next_report) {
      const auto [rss, fds] = resources();
      std::cout << "cycle=" << cycle << " elapsed="
                << std::chrono::duration_cast<std::chrono::seconds>(Clock::now() - started).count()
                << " rss_kib=" << rss << " fds=" << fds << " color=" << streams[0].counts[0]
                << " depth=" << streams[1].counts[0] << '\n'
                << std::flush;
      next_report += 10s;
    }
    std::this_thread::sleep_for(2ms);
  }
  for (int i = 0; i < 2; ++i) {
    const auto & stream = streams[i];
    check(stream.shared > static_cast<uint64_t>(seconds * 25) &&
              stream.info_matches > static_cast<uint64_t>(seconds * 25),
        "insufficient sustained shared frames/info (expected at least 25 Hz)");
    check(stream.counts[0] == stream.counts[1] && stream.shared == stream.counts[0],
        "unmatched consumers in steady capture");
    const double span = static_cast<double>(stream.last_stamp - stream.first_stamp) / 1e9;
    check(span >= seconds - 1.0, "capture ended before continuous duration");
    std::cout << "cycle=" << cycle << ' ' << (i == 0 ? "color" : "depth")
              << " received_a=" << stream.counts[0] << " received_b=" << stream.counts[1]
              << " shared=" << stream.shared << " info_matches=" << stream.info_matches
              << " observed_hz=" << (stream.counts[0] - 1) / span
              << " timestamp_gaps_over_50ms=" << stream.gaps << '\n'
              << std::flush;
  }

  retaining = true;
  spin_for(1s);
  executor.remove_node(camera);
  camera.reset();
  spin_for(100ms);
  std::cout << "cycle=" << cycle
            << " backend_plugin_mapped_after_destroy=" << backend_plugin_mapped() << '\n'
            << std::flush;
  check(!streams[0].retained[1].empty() && !streams[0].hashes.empty(),
      "no retained color frame for shutdown lease check");
  auto retained = streams[0].retained[1].front()->dmabuf;
  const int fd = retained->fd();
  const auto hash = streams[0].hashes.front();
  check(fcntl(fd, F_GETFD) != -1 && pixel_hash(*streams[0].retained[1].front()) == hash,
      "camera shutdown invalidated retained fd/pixels");
  for (auto & stream : streams) {
    stream.pending.clear();
    stream.retained[0].clear();
    stream.retained[1].clear();
  }
  executor.remove_node(consumer);
  image_subscriptions.clear();
  info_subscriptions.clear();
  consumer.reset();
  check(fcntl(fd, F_GETFD) != -1, "standalone dmabuf lost shutdown lease");
  retained.reset();
  check(fcntl(fd, F_GETFD) == -1, "last retained DMA reference did not close fd");
  const auto [rss, fds] = resources();
  std::cout << "cycle=" << cycle << " PASS: camera destructor/join, shutdown lease, final close "
            << "rss_kib=" << rss << " fds=" << fds << '\n'
            << std::flush;
}

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "Usage: realsense_hardware_ipc_test SERIAL SECONDS CYCLES\n";
    return 1;
  }
  try {
    const std::string serial = argv[1];
    const int seconds = std::stoi(argv[2]), cycles = std::stoi(argv[3]);
    check(seconds >= 5 && seconds <= 3600 && cycles >= 1 && cycles <= 10,
        "invalid "
        "duration/cycles");
    rclcpp::init(argc, argv);
    for (int cycle = 1; cycle <= cycles; ++cycle) {
      run_cycle(serial, seconds, cycle);
      std::this_thread::sleep_for(2s);
    }
    rclcpp::shutdown();
    std::cout << "PASS: real hardware adapted IPC and repeated CameraNode restart\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
