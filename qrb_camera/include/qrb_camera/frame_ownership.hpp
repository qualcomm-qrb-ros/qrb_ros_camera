// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#ifndef QRB_CAMERA__FRAME_OWNERSHIP_HPP_
#define QRB_CAMERA__FRAME_OWNERSHIP_HPP_

#include "camera_interface/camera_types.hpp"

namespace qrb_camera
{
// Keep the shared_ptr control block/destruction code in the SDK-free core, not in a
// removable backend. The caller must keep the core loaded while retaining this owner.
std::shared_ptr<const CameraIntrinsicParam> make_intrinsics(CameraIntrinsicParam value);
}  // namespace qrb_camera

#endif  // QRB_CAMERA__FRAME_OWNERSHIP_HPP_
