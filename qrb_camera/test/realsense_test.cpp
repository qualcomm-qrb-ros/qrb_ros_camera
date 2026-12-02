// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
// RealSense hardware smoke test. Goes through CameraManager and the installed
// camera_backend_realsense plugin only: links no librealsense and never constructs the
// concrete camera class.
//
//   qrb_realsense_test [<serial> | --index <n>]
//
// <serial> opens that device (create_camera(serial, "realsense")); --index <n> (default 0)
// picks the n-th RealSense device the backend listed (sorted by serial number).
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "qrb_camera/camera_manager.hpp"

int main(int argc, char ** argv)
{
  std::string serial;
  long wanted_index = 0;
  if (argc == 2 && std::string(argv[1]) != "--index") {
    serial = argv[1];
  } else if (argc == 3 && std::string(argv[1]) == "--index") {
    char * end = nullptr;
    wanted_index = std::strtol(argv[2], &end, 10);
    if (end == argv[2] || *end != '\0' || wanted_index < 0) {
      std::cerr << "invalid --index " << argv[2] << std::endl;
      return 2;
    }
  } else if (argc != 1) {
    std::cerr << "usage: " << argv[0] << " [<serial> | --index <n>]" << std::endl;
    return 2;
  }

  // Load only the RealSense backend, whatever the platform configuration lists.
  qrb_camera::CameraManager manager({"realsense"});
  std::vector<std::string> serials;
  for (const auto & entry : manager.list_cameras()) {
    if (entry.backend == "realsense") {
      serials.push_back(entry.id);
      std::cout << "realsense[" << serials.size() - 1 << "] " << entry.id << " "
                << entry.description << std::endl;
    }
  }
  if (serial.empty()) {
    if (static_cast<std::size_t>(wanted_index) >= serials.size()) {
      std::cerr << "no RealSense device at index " << wanted_index << " (" << serials.size()
                << " listed)" << std::endl;
      return 1;
    }
    serial = serials[static_cast<std::size_t>(wanted_index)];
  }

  qrb_camera::CameraConfigure config{};
  config.camera_id = static_cast<int>(wanted_index);
  config.camera_type = "realsense";
  config.serial_number = serial;
  config.stream_size = 2;
  config.stream_names = {"color", "depth"};
  config.stream_sources = {"color", "depth"};
  config.stream_formats = {"rgb8", "16UC1"};
  config.stream_widths = {640, 640};
  config.stream_heights = {480, 480};
  config.stream_fps = {30, 30};
  config.stream_type = {qrb_camera::StreamType::Track, qrb_camera::StreamType::Track};
  std::atomic<unsigned int> colors{0}, depths{0};
  const int index = manager.create_camera(serial, "realsense");
  if (index < 0 || !manager.set_camera_parameter(index, config) ||
      !manager.register_callback(
          index,
          [&](std::unique_ptr<qrb_camera::CameraFrame> frame) {
            if (!frame->buffer_owner || !frame->intrinsics || frame->fd < 0) {
              return;
            }
            auto & counter = frame->stream_name == "depth" ? depths : colors;
            if (++counter == 1) {
              std::cout << frame->stream_name << " " << frame->width << "x" << frame->height << " "
                        << frame->format << " stride=" << frame->stride
                        << " timestamp=" << frame->timestamp
                        << " domain=" << frame->timestamp_domain
                        << " fx=" << frame->intrinsics->camera_matrix[0]
                        << " cx=" << frame->intrinsics->camera_matrix[2]
                        << " depth_scale=" << frame->depth_scale << std::endl;
            }
          }) ||
      !manager.start_camera(index)) {
    return 1;
  }
  std::cout << "serial=" << serial << " device_now_ns=" << manager.device_now_ns(index)
            << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(5));
  manager.stop_camera(index);
  manager.destroy_camera(index);
  std::cout << "color=" << colors << " depth=" << depths << std::endl;
  return colors > 0 && depths > 0 ? 0 : 1;
}
