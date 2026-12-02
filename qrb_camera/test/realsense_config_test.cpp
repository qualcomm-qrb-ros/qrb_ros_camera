// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <iostream>
#include <stdexcept>

#include "qrb_camera/realsense_support.hpp"

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}
}  // namespace

int main()
{
  try {
    qrb_camera::CameraParam native;
    native.track_params = {
        {640, 480, 30, "rgb8", 0, "color", "color"}, {640, 480, 30, "16UC1", 0, "depth", "depth"}};
    const auto valid = [](const qrb_camera::CameraParam & param) {
      return qrb_camera::realsense::validate_options(param).empty();
    };
    check(valid(native), "valid native configuration rejected");
    for (const auto & format : {"mono8", "mono16"}) {
      auto infrared = native;
      infrared.track_params = {{640, 480, 30, format, 0, "ir", "infrared1"}};
      check(valid(infrared), "valid infrared rejected");
    }
    auto invalid = native;
    invalid.track_params[0].source = "infrared1";
    check(!valid(invalid), "infrared RGB accepted");
    invalid = native;
    invalid.track_params[1].format = "mono16";
    check(!valid(invalid), "non-Z16 depth accepted");
    invalid = native;
    invalid.track_params[0].source = "unknown";
    check(!valid(invalid), "unknown source accepted");
    invalid = native;
    invalid.track_params[0].width = 0;
    check(!valid(invalid), "zero width accepted");
    invalid = native;
    invalid.track_params[0].height = 0;
    check(!valid(invalid), "zero height accepted");
    invalid = native;
    invalid.track_params[0].frame_rate = 241;
    check(!valid(invalid), "invalid fps accepted");
    invalid = native;
    invalid.track_params[1] = invalid.track_params[0];
    check(!valid(invalid), "duplicate source/name accepted");
    invalid = native;
    invalid.buffer_count = 0;
    check(!valid(invalid), "empty pool accepted");
    invalid = native;
    invalid.buffer_count = 65;
    check(!valid(invalid), "oversized pool accepted");
    invalid = native;
    invalid.dma_heap.clear();
    check(!valid(invalid), "empty DMA heap path accepted");
    invalid = native;
    invalid.snapshot_params.push_back(invalid.track_params[0]);
    check(!valid(invalid), "snapshot stream accepted");
    auto motion = qrb_camera::CameraParam{};
    motion.realsense.enable_accel = true;
    motion.realsense.enable_gyro = true;
    check(valid(motion), "motion-only configuration rejected");
    motion.realsense.enable_accel = motion.realsense.enable_gyro = false;
    check(!valid(motion), "configuration without any stream accepted");
    for (const auto & source : {"fisheye1", "fisheye2", "confidence"}) {
      auto extra = native;
      extra.track_params.push_back({640, 480, 30, "mono8", 0, "extra", source});
      check(valid(extra), "fisheye/confidence mono8 rejected");
      extra.track_params.back().format = "mono16";
      check(!valid(extra), "fisheye/confidence mono16 accepted");
    }
    invalid = native;
    invalid.realsense.align_to = "depth";
    check(valid(invalid), "align configuration rejected");
    invalid.track_params.pop_back();
    check(!valid(invalid), "align without depth accepted");
    invalid = native;
    invalid.realsense.enable_pointcloud = true;
    invalid.realsense.pointcloud_buffer_count = 0;
    check(!valid(invalid), "empty point cloud pool accepted");
    std::cout << "PASS: SDK-free config bounds and source/format validation\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
