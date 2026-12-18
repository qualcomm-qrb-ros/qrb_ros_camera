# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(qrb_camera VERSION 3.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(camera_interface 3.1 REQUIRED)
find_package(plugin_discovery 0.3 REQUIRED)

include(GNUInstallDirs)
include(CTest)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# CameraManager loads plugins through their manifests. This package knows no vendor SDK
# and neither builds nor links a concrete backend.
plugin_discovery_plugin_dir(camera QRB_CAMERA_PLUGIN_DIR)
add_library(qrb_camera SHARED src/camera_manager.cpp)
add_library(qrb_camera::qrb_camera ALIAS qrb_camera)
target_include_directories(qrb_camera
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE src)
target_link_libraries(qrb_camera PUBLIC
  camera_interface::camera_interface plugin_discovery::plugin_discovery)
target_compile_definitions(qrb_camera PRIVATE QRB_CAMERA_PLUGIN_DIR="${QRB_CAMERA_PLUGIN_DIR}")
target_compile_options(qrb_camera PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(qrb_camera PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 3)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS qrb_camera EXPORT qrb_cameraTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
ament_export_targets(qrb_cameraTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(camera_interface plugin_discovery)

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_package()
