/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
// Private to the RealSense backend plugin (camera_backend_realsense). Not installed:
// applications reach it through CameraManager and RealSenseBackend::open() only.
#ifndef CAMERA_BACKEND_REALSENSE__REALSENSE_CAMERA_HPP_
#define CAMERA_BACKEND_REALSENSE__REALSENSE_CAMERA_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "camera_interface/camera_interface.hpp"

namespace qrb_camera
{
// One RealSense device, pinned to the serial number RealSenseBackend::probe() listed.
// start_camera() looks the serial up again and fails if it is gone; it never falls back to
// an enumeration index. A non-empty CameraParam::serial_number must match the pinned one.
// Frame timestamps and now_ns() are system (Unix epoch) ns.
class RealSenseCamera : public ICameraDevice
{
public:
  RealSenseCamera(uint32_t camera_id, std::string serial_number);
  ~RealSenseCamera() override;
  void add_listener(ICameraListener * listener) override;
  void remove_listener(ICameraListener * listener) override;
  void set_param(std::vector<CameraParam> & param) override;
  bool init() override;
  int start_camera() override;
  int stop_camera() override;
  int64_t now_ns() const override;

  const std::string & serial_number() const { return serial_number_; }

private:
  void teardown();
  struct Impl;
  const std::string serial_number_;
  std::unique_ptr<Impl> impl_;
};
}  // namespace qrb_camera
#endif  // CAMERA_BACKEND_REALSENSE__REALSENSE_CAMERA_HPP_
