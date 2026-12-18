/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <iostream>
#include <memory>

#include "qrb_camera/camera_manager.hpp"

int main()
{
  // The backend is installed in its own prefix, discovered from AMENT_PREFIX_PATH.
  qrb_camera::CameraManager manager({"contract"});
  const auto cameras = manager.list_cameras();
  if (cameras.size() != 1 || cameras[0].backend != "contract" || cameras[0].id != "7") {
    std::cerr << "Independent backend was not discovered\n";
    return 1;
  }
  const int index = manager.create_camera(7);
  qrb_camera::CameraConfigure config;
  config.stream_size = 1;
  config.stream_names = {"test"};
  config.stream_formats = {"nv12"};
  config.stream_widths = {640};
  config.stream_heights = {480};
  config.stream_fps = {30};
  config.stream_type = {qrb_camera::StreamType::Track};
  bool received = false;
  if (index < 0 || !manager.set_camera_parameter(index, config) ||
      !manager.register_callback(
          index,
          [&](std::unique_ptr<qrb_camera::CameraFrame> frame) {
            received = frame && frame->width == 640 && frame->height == 480 &&
                       frame->stream_name == "test";
          }) ||
      !manager.start_camera(index) || !received || manager.device_now_ns(index) != 1000007 ||
      !manager.destroy_camera(index)) {
    std::cerr << "Independent backend lifecycle failed\n";
    return 1;
  }
  return 0;
}
