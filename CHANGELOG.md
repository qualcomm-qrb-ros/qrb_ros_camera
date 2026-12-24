# Changelog for package qrb_ros_camera

## 3.0.0 (2026-12-22)

- Load the camera backends through plugin_discovery: the platform configuration selects
  the backend, the code never checks the SoC; `camera_backend` parameter for a manual choice.
- Keep all source in this repository, with independent `camera_interface`, `qrb_camera`,
  `camera_backend_qmmf` and `camera_backend_qcarcam` packages, all version 3.0.0.
- Export the public contract as `camera_interface::camera_interface` (plugin domain
  `camera` 1.0); the manager library is `libqrb_camera.so.3`.
- Each backend owns its vendor SDK detection and build settings; select the backend
  packages to build. A selected backend without its SDK fails instead of being skipped.
- One Debian source package per directory; the backend packages replace the
  `ros-jazzy-qrb-camera-backend-*` 2.0.2 packages.
- QMMF: convert frame timestamps with `CLOCK_MONOTONIC_RAW` instead of the NTP-slewed
  `CLOCK_BOOTTIME`; the published stamps were off by up to tens of milliseconds.
- The time offset follows the backend's clock and is recomputed every second.
- Add an installed-package contract test for standalone backend builds and plugin discovery.

## 2.0.1 (2025-09-5)

- Fix msg frame_id error issue
- Add OX03F10 camera config file
- update document to support ubuntu as tier 1 platform
- Contributors: Zhanye Lin, Peng Wang

## 2.0.0 (2025-05-30)

- First version for jazzy
- Support build in Docker
- Add qrb_camera library for developer easy to use qcom camera hardware
- Contributors: Zhanye Lin


## 1.0.0 (2024-07-16)

- Initial version release for Humble
- Support build in QCLINUX SDK
- Contributors: Tian Ding
