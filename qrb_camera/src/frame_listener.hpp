/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef QRB_CAMERA__FRAME_LISTENER_HPP_
#define QRB_CAMERA__FRAME_LISTENER_HPP_

#include <exception>
#include <iostream>
#include <memory>
#include <utility>

#include "camera_interface/camera_interface.hpp"

namespace qrb_camera
{
// The one listener for every backend. Owned frames retain their shared leases; legacy
// ICameraFrame data is still valid only during the consumer's callback.
class FrameListener : public ICameraListener
{
public:
  explicit FrameListener(ImageCallback image_cb) : image_cb_(std::move(image_cb)) {}
  explicit FrameListener(CameraDataCallbacks callbacks) : callbacks_(std::move(callbacks)) {}

  void on_preview_frame(ICameraFrame * frame) override
  {
    if (frame != nullptr && image_cb_) {
      invoke([&] { image_cb_(convert(*frame)); });
    }
  }

  void on_owned_frame(const CameraFrame & frame) override
  {
    if (image_cb_) {
      invoke([&] { image_cb_(std::make_unique<CameraFrame>(frame)); });
    }
  }

  void on_motion(const CameraMotion & frame) override
  {
    if (callbacks_.motion) {
      invoke([&] { callbacks_.motion(frame); });
    }
  }
  void on_pose(const CameraPose & frame) override
  {
    if (callbacks_.pose) {
      invoke([&] { callbacks_.pose(frame); });
    }
  }
  void on_frame_metadata(const CameraMetadata & metadata) override
  {
    if (callbacks_.metadata) {
      invoke([&] { callbacks_.metadata(metadata); });
    }
  }
  void on_device_info(const CameraDeviceInfo & info) override
  {
    if (callbacks_.device_info) {
      invoke([&] { callbacks_.device_info(info); });
    }
  }
  void on_pointcloud(const CameraPointCloud & frame) override
  {
    if (callbacks_.pointcloud) {
      invoke([&] { callbacks_.pointcloud(frame); });
    }
  }

  void on_error() override
  {
    if (callbacks_.error) {
      invoke([&] { callbacks_.error(); });
    } else {
      std::cout << "[ERROR] [CameraManager]: camera error reported by the backend" << std::endl;
    }
  }

  static std::unique_ptr<CameraFrame> convert(const ICameraFrame & in)
  {
    auto out = std::make_unique<CameraFrame>();
    out->stream_name = in.frame_source;
    out->frame_id = in.index;
    out->size = in.size;
    out->width = in.width;
    out->height = in.height;
    out->stride = in.stride;
    out->slice = in.slice;
    out->format = in.format;
    out->timestamp = static_cast<int64_t>(in.timestamp);
    out->fd = in.fd;
    out->data = in.data;
    out->orientation = in.orientation;
    return out;
  }

private:
  template <class Callback>
  static void invoke(Callback && callback)
  {
    try {
      callback();
    } catch (const std::exception & error) {
      std::cerr << "[ERROR] [CameraManager]: consumer callback: " << error.what() << std::endl;
    } catch (...) {
      std::cerr << "[ERROR] [CameraManager]: consumer callback threw" << std::endl;
    }
  }

  ImageCallback image_cb_;
  CameraDataCallbacks callbacks_;
};
}  // namespace qrb_camera

#endif  // QRB_CAMERA__FRAME_LISTENER_HPP_
