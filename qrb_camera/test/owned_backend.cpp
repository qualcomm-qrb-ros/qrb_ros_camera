/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// An unloadable camera backend plugin without a vendor SDK (camera interface 2.x), used by
// the ownership tests (qrb_camera/test/plugin_ownership_test.cpp and
// qrb_ros_camera/test/src/plugin_ownership_conversion_test.cpp). Nothing here is installed.
//
// probe() reports one camera under an opaque serial id (leading zeros: never a number).
// init() allocates two independent DmaBufferPool owners (image, point cloud) in the stable
// qrb_camera core; start_camera() fills one lease of each with a known pattern and emits an
// owned image frame (with intrinsics created by the non-inline qrb_camera::make_intrinsics)
// and an owned point cloud through every listener, synchronously, then drops its own
// references. The plugin keeps no lease after start_camera() returns.
//
// Rules that keep this library unloadable while consumers still hold its frames:
//  - every shared_ptr control block and deleter a consumer can end up owning is created in
//    libqrb_camera (DmaBufferPool::acquire, make_intrinsics): no std::make_shared, no
//    shared_ptr constructed from a raw pointer or a lambda here;
//  - no threads, no thread_local, no <iostream>, no function-local statics in inline code;
//  - built with -fno-gnu-unique (GCC) so that no STB_GNU_UNIQUE symbol pins it in memory.
//
// Compile definitions (all optional; the tests use the same defaults):
//   OWNED_BACKEND_CLASS  class name inside namespace owned_camera   (default OwnedBackend)
//   OWNED_BACKEND_NAME   backend name, as in the manifest            (default "owned")
//   OWNED_BACKEND_SERIAL the one opaque device id probe() reports    (default "001622070408")

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera_interface/camera_interface.hpp"
#include "qrb_camera/dma_buffer_pool.hpp"
#include "qrb_camera/frame_ownership.hpp"

#ifndef OWNED_BACKEND_CLASS
#define OWNED_BACKEND_CLASS OwnedBackend
#endif
#ifndef OWNED_BACKEND_NAME
#define OWNED_BACKEND_NAME "owned"
#endif
#ifndef OWNED_BACKEND_SERIAL
#define OWNED_BACKEND_SERIAL "001622070408"
#endif

namespace
{
// Keep in sync with the tests: byte i of a buffer filled with `seed`.
constexpr uint32_t kImageSeed = 0x3c;
constexpr uint32_t kCloudSeed = 0xa5;
uint8_t pattern(uint32_t seed, std::size_t i)
{
  return static_cast<uint8_t>((i * 131u + (i >> 8) + seed * 7u) & 0xffu);
}

// Point cloud layout: 16 x 1 xyz float points.
constexpr uint32_t kCloudWidth = 16;
constexpr uint32_t kCloudPointStep = 12;
constexpr std::size_t kCloudBytes = 4096;

constexpr int64_t kClockBase = 1000000000LL;  // 1 s, a valid ROS stamp

class Device : public qrb_camera::ICameraDevice
{
public:
  explicit Device(std::string serial) : ICameraDevice(0), serial_(std::move(serial)) {}
  ~Device() override = default;

  void add_listener(qrb_camera::ICameraListener * listener) override
  {
    listeners_.push_back(listener);
  }

  void remove_listener(qrb_camera::ICameraListener * listener) override
  {
    listeners_.erase(std::remove(listeners_.begin(), listeners_.end(), listener), listeners_.end());
  }

  void set_param(std::vector<qrb_camera::CameraParam> & param) override { param_ = param; }

  bool init() override
  {
    if (param_.empty() || param_[0].track_params.empty()) {
      return false;
    }
    const auto & camera = param_[0];
    const auto & track = camera.track_params[0];
    try {
      layout_ = qrb_camera::image_layout(track.width, track.height, track.format);
      const uint32_t count = std::max<uint32_t>(1, std::min<uint32_t>(camera.buffer_count, 4));
      // Two independent owners: releasing every image lease never closes a cloud fd.
      image_pool_ =
          std::make_unique<qrb_camera::DmaBufferPool>(camera.dma_heap, layout_.size, count);
      cloud_pool_ =
          std::make_unique<qrb_camera::DmaBufferPool>(camera.dma_heap, kCloudBytes, count);
    } catch (const std::exception &) {
      image_pool_.reset();
      cloud_pool_.reset();
      return false;
    }
    stream_ = track;
    return true;
  }

  int start_camera() override
  {
    if (!image_pool_ || !cloud_pool_) {
      return -1;
    }
    is_working_ = true;
    try {
      emit();
    } catch (const std::exception &) {
      is_working_ = false;
      return -1;
    }
    return 0;
  }

  int stop_camera() override
  {
    is_working_ = false;
    return 0;
  }

  int64_t now_ns() const override { return kClockBase + 7; }

private:
  void emit()
  {
    auto image = image_pool_->acquire();
    auto cloud = cloud_pool_->acquire();
    if (!image || !cloud) {
      throw std::runtime_error("owned backend: pool exhausted");
    }
    const std::size_t image_used = static_cast<std::size_t>(layout_.stride) * stream_.height;
    image->write_cpu(image_used, [](uint8_t * out, std::size_t used) {
      for (std::size_t i = 0; i < used; ++i) {
        out[i] = pattern(kImageSeed, i);
      }
    });
    const std::size_t cloud_used = static_cast<std::size_t>(kCloudWidth) * kCloudPointStep;
    cloud->write_cpu(cloud_used, [](uint8_t * out, std::size_t used) {
      for (std::size_t i = 0; i < used; ++i) {
        out[i] = pattern(kCloudSeed, i);
      }
    });

    qrb_camera::CameraIntrinsicParam intrinsic;
    intrinsic.width = stream_.width;
    intrinsic.height = stream_.height;
    intrinsic.distortion_model = "plumb_bob_owned_by_core_not_by_the_plugin";  // beyond SSO
    intrinsic.distortion_params = {0.1, 0.2, 0.3, 0.4, 0.5};
    intrinsic.camera_matrix[0] = 150;
    intrinsic.camera_matrix[2] = 31.5;
    intrinsic.camera_matrix[4] = 151;
    intrinsic.camera_matrix[5] = 3.5;
    intrinsic.camera_matrix[8] = 1;
    intrinsic.projection_matrix[0] = 150;
    intrinsic.projection_matrix[10] = 1;

    const int64_t stamp = now_ns() - 100;
    qrb_camera::CameraFrame frame;
    frame.stream_name = stream_.name;
    frame.frame_id = 1;
    frame.size = layout_.size;
    frame.width = stream_.width;
    frame.height = stream_.height;
    frame.stride = layout_.stride;
    frame.slice = layout_.slice;
    frame.format = stream_.format;
    frame.timestamp = stamp;
    frame.arrival_timestamp = stamp + 1;
    frame.timestamp_domain = "owned_fake_clock";
    frame.fd = image->fd;
    frame.data = image->data;
    frame.buffer_owner = image;  // the core lease's own control block, no new one here
    frame.intrinsics = qrb_camera::make_intrinsics(std::move(intrinsic));

    qrb_camera::CameraPointCloud points;
    points.stamp.stream_name = "points";
    points.stamp.frame_number = 1;
    points.stamp.timestamp = stamp;
    points.stamp.arrival_timestamp = stamp + 1;
    points.stamp.timestamp_domain = "owned_fake_clock";
    points.width = kCloudWidth;
    points.height = 1;
    points.point_step = kCloudPointStep;
    points.row_step = kCloudWidth * kCloudPointStep;
    points.colored = false;
    points.fd = cloud->fd;
    points.size = kCloudBytes;
    points.buffer_owner = cloud;

    // Drop the local leases first: only the listeners' copies keep the buffers.
    image.reset();
    cloud.reset();
    for (auto * listener : listeners_) {
      listener->on_owned_frame(frame);
      listener->on_pointcloud(points);
    }
  }

  std::string serial_;
  std::vector<qrb_camera::ICameraListener *> listeners_;
  std::vector<qrb_camera::CameraParam> param_;
  qrb_camera::StreamParam stream_;
  qrb_camera::ImageLayout layout_{0, 0, 0};
  std::unique_ptr<qrb_camera::DmaBufferPool> image_pool_;
  std::unique_ptr<qrb_camera::DmaBufferPool> cloud_pool_;
};
}  // namespace

namespace owned_camera
{
class OWNED_BACKEND_CLASS : public qrb_camera::ICameraBackend
{
public:
  std::string name() const override { return OWNED_BACKEND_NAME; }

  plugin_discovery::ProbeResult probe() override
  {
    std::vector<plugin_discovery::DeviceInfo> devices;
    devices.push_back({OWNED_BACKEND_SERIAL, "", "owned fake camera (opaque serial)"});
    return plugin_discovery::ProbeResult::ok(std::move(devices));
  }

  std::unique_ptr<qrb_camera::ICameraDevice> open(
      const plugin_discovery::DeviceInfo & device) override
  {
    if (device.id != OWNED_BACKEND_SERIAL) {
      return nullptr;
    }
    return std::make_unique<Device>(device.id);
  }
};
}  // namespace owned_camera

PLUGIN_DISCOVERY_REGISTER_BACKEND(owned_camera::OWNED_BACKEND_CLASS, qrb_camera::ICameraBackend)
