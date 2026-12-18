# Changelog for package qrb_ros_camera

## Camera package split 3.1.0 (2026-12-07)

- Keep all source in this repository, with independent `camera_interface`, `qrb_camera`,
  `camera_backend_qmmf` and `camera_backend_qcarcam` packages.
- Export the public contract as `camera_interface::camera_interface`; preserve C++ type
  names, virtual functions, plugin names, camera domain version 1.0 and manager SOVERSION 3.
- Move vendor SDK detection and build settings into each backend; select backend packages
  instead of using `QRB_CAMERA_BACKEND_*` switches on the manager.
- Split Debian source packages and add migration metadata for the previously bundled files.
- Add an installed-package contract test for standalone backend builds and plugin discovery.
- The ROS node remains version 3.0.0 and now requires the manager package >= 3.1.0.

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
