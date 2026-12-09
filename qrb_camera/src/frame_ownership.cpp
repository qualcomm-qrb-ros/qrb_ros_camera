// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "qrb_camera/frame_ownership.hpp"

#include <utility>

namespace qrb_camera
{
std::shared_ptr<const CameraIntrinsicParam> make_intrinsics(CameraIntrinsicParam value)
{
  return std::make_shared<CameraIntrinsicParam>(std::move(value));
}
}  // namespace qrb_camera
