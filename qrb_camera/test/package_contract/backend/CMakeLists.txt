# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(camera_contract_backend LANGUAGES CXX)
find_package(camera_interface 3.0 REQUIRED)
find_package(plugin_discovery 0.3 REQUIRED)

# This is a separate CMake project: the manager target must not be pulled in by the
# interface package, and only installed interface headers are available to this backend.
if(TARGET qrb_camera::qrb_camera)
  message(FATAL_ERROR "camera_interface unexpectedly exports CameraManager")
endif()
add_library(contract_events SHARED ../../fake_events.cpp)
add_library(contract_backend SHARED ../../fake_backend.cpp)
target_compile_definitions(contract_backend PRIVATE
  FAKE_CLASS=ContractBackend FAKE_BACKEND="contract" FAKE_UPPER="CONTRACT" FAKE_DEVICES="7")
target_link_libraries(contract_backend PRIVATE
  camera_interface::camera_interface contract_events)
# Keep the fixture's event library beside its plugin, with no manager dependency.
set_target_properties(contract_backend PROPERTIES INSTALL_RPATH "$ORIGIN")
install(TARGETS contract_events LIBRARY DESTINATION lib/camera)
plugin_discovery_add_plugin(
  TARGET contract_backend DOMAIN camera NAME camera/ContractBackend
  CLASS fake_camera::ContractBackend BASE qrb_camera::ICameraBackend BACKEND contract)
