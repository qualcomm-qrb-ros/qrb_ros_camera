# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(camera_interface VERSION 3.0.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(plugin_discovery 0.3 REQUIRED)
include(GNUInstallDirs)

# Shared camera contract only: no CameraManager, backend implementation or vendor SDK.
# The C++ namespace and plugin domain version remain unchanged by the package split.
add_library(camera_interface INTERFACE)
add_library(camera_interface::camera_interface ALIAS camera_interface)
target_compile_features(camera_interface INTERFACE cxx_std_17)
target_include_directories(camera_interface INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(camera_interface INTERFACE plugin_discovery::plugin_discovery)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS camera_interface EXPORT camera_interfaceTargets)
ament_export_targets(camera_interfaceTargets)
ament_export_dependencies(plugin_discovery)
ament_package()
