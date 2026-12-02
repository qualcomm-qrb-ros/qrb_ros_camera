/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

// The RealSense (librealsense2) camera backend registered with plugin_discovery.
//
// probe() lists the connected devices sorted by serial number: DeviceInfo::id is the opaque
// serial number (not a decimal index), so the backend does not declare "unlisted_ids" and
// only the listed serials can be opened. The position in that sorted list is the stable
// enumeration index applications may select by (CameraManager enumeration), and is the
// ICameraDevice id. open() pins the device to its serial; start_camera() re-checks that the
// serial is connected and enables only that device in the SDK, so a change of the USB
// enumeration order cannot select another camera. No hot-plug or reconnection: a device
// connected after probe() needs a new CameraManager.

#include <algorithm>
#include <cstdint>
#include <exception>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera_interface/camera_interface.hpp"
#include "realsense_camera.hpp"

namespace qrb_camera
{
namespace
{
std::string info_or_empty(const rs2::device & device, rs2_camera_info info)
{
  try {
    if (device.supports(info)) {
      return device.get_info(info);
    }
  } catch (const std::exception &) {
  }
  return {};
}
}  // namespace

class RealSenseBackend : public ICameraBackend
{
public:
  std::string name() const override { return "realsense"; }

  // Loaded because a configuration or the caller lists it, or because it is installed and
  // nothing is configured: no device or a failing SDK query is then a fault of this machine
  // (reported, never fatal for the other backends), not "unsupported".
  plugin_discovery::ProbeResult probe() override
  {
    serials_.clear();
    std::vector<plugin_discovery::DeviceInfo> devices;
    std::size_t without_serial = 0;
    try {
      rs2::context context;
      for (auto && device : context.query_devices()) {
        const std::string serial = info_or_empty(device, RS2_CAMERA_INFO_SERIAL_NUMBER);
        const std::string model = info_or_empty(device, RS2_CAMERA_INFO_NAME);
        if (serial.empty()) {
          ++without_serial;
          std::cerr << "[RealSense] ignoring device '" << model
                    << "': it reports no serial number, so it cannot be pinned" << std::endl;
          continue;
        }
        const bool duplicate = std::any_of(devices.begin(), devices.end(),
            [&](const plugin_discovery::DeviceInfo & d) { return d.id == serial; });
        if (duplicate) {
          continue;  // the SDK may list one device per backend; the serial identifies it
        }
        const std::string firmware = info_or_empty(device, RS2_CAMERA_INFO_FIRMWARE_VERSION);
        const std::string usb = info_or_empty(device, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);
        std::string description =
            (model.empty() ? std::string("RealSense device") : model) + " serial " + serial;
        if (!firmware.empty()) {
          description += " fw " + firmware;
        }
        if (!usb.empty()) {
          description += " usb " + usb;
        }
        devices.push_back(
            {serial, info_or_empty(device, RS2_CAMERA_INFO_PHYSICAL_PORT), description});
      }
    } catch (const rs2::error & error) {
      return plugin_discovery::ProbeResult::fault(std::string("RealSense device query failed: ") +
                                                  error.what() + " (" +
                                                  error.get_failed_function() + ")");
    } catch (const std::exception & error) {
      return plugin_discovery::ProbeResult::fault(
          std::string("RealSense device query failed: ") + error.what());
    }
    if (devices.empty()) {
      if (without_serial > 0) {
        return plugin_discovery::ProbeResult::fault(std::to_string(without_serial) +
                                                    " RealSense device(s) found but none reports a "
                                                    "serial number");
      }
      return plugin_discovery::ProbeResult::fault(
          "no RealSense device connected (check the USB connection and the device permissions)");
    }
    std::sort(devices.begin(), devices.end(),
        [](const plugin_discovery::DeviceInfo & a, const plugin_discovery::DeviceInfo & b) {
          return a.id < b.id;
        });
    for (const auto & device : devices) {
      serials_.push_back(device.id);
    }
    return plugin_discovery::ProbeResult::ok(std::move(devices));
  }

  // `device.id` must be a serial number probe() listed; the device is pinned to it.
  std::unique_ptr<ICameraDevice> open(const plugin_discovery::DeviceInfo & device) override
  {
    const auto found = std::find(serials_.begin(), serials_.end(), device.id);
    if (device.id.empty() || found == serials_.end()) {
      throw std::invalid_argument("RealSense serial '" + device.id + "' was not listed by probe()");
    }
    const auto index = static_cast<uint32_t>(found - serials_.begin());
    return std::make_unique<RealSenseCamera>(index, device.id);
  }

private:
  std::vector<std::string> serials_;  // sorted, as reported by the last probe()
};
}  // namespace qrb_camera

PLUGIN_DISCOVERY_REGISTER_BACKEND(qrb_camera::RealSenseBackend, qrb_camera::ICameraBackend)
