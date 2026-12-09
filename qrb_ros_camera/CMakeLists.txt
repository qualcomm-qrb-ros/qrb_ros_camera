# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.8.2)
project(qrb_ros_camera VERSION 4.0.0 LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -g)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Plain CMake packages (no ROS): linked explicitly through their imported targets.
# No camera backend or vendor SDK: backends (QMMF, QCarCam, RealSense, ...) are
# plugins of qrb_camera, loaded at run time through plugin_discovery.
find_package(qrb_camera 4.0 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

include_directories(include)
include_directories(${YAML_CPP_INCLUDE_DIRS})

ament_auto_add_library(camera_node SHARED
  src/camera_node.cpp
  src/configure_parser.cpp
  src/frame_conversion.cpp
  src/data_conversion.cpp
  src/realsense_publishers.cpp
)
target_link_libraries(camera_node
  qrb_camera::qrb_camera
  ${YAML_CPP_LIBRARIES}
)

rclcpp_components_register_nodes(camera_node "qrb_ros::camera::CameraNode")

if(BUILD_TESTING)
  # SDK-free tests (no backend plugin, no camera): parser/backend selection, frame and data
  # conversion, DMA cloud and intra-process leases. Return 77 (skipped) without /dev/dma_heap/system.
  ament_auto_add_executable(realsense_integration_test test/src/realsense_integration_test.cpp)
  target_link_libraries(realsense_integration_test camera_node qrb_camera::qrb_camera)
  target_compile_definitions(realsense_integration_test PRIVATE
    QRB_ROS_CAMERA_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  add_test(NAME realsense_integration_test COMMAND realsense_integration_test)
  set_tests_properties(realsense_integration_test PROPERTIES SKIP_RETURN_CODE 77)

  # Test-only plugin: no SDK, no installation or direct linkage into the host executable.
  add_library(qrb_ros_camera_owned_backend SHARED
    ../qrb_camera/test/owned_backend.cpp)
  target_link_libraries(qrb_ros_camera_owned_backend PRIVATE qrb_camera::qrb_camera)
  target_compile_options(qrb_ros_camera_owned_backend PRIVATE
    $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
  ament_auto_add_executable(plugin_ownership_conversion_test
    test/src/plugin_ownership_conversion_test.cpp)
  target_link_libraries(plugin_ownership_conversion_test
    camera_node qrb_camera::qrb_camera ${CMAKE_DL_LIBS})
  target_compile_definitions(plugin_ownership_conversion_test PRIVATE
    OWNED_BACKEND_LIBRARY="$<TARGET_FILE:qrb_ros_camera_owned_backend>")
  add_dependencies(plugin_ownership_conversion_test qrb_ros_camera_owned_backend)
  add_test(NAME plugin_ownership_conversion_test COMMAND plugin_ownership_conversion_test)
  set_tests_properties(plugin_ownership_conversion_test PROPERTIES SKIP_RETURN_CODE 77)

  # Hardware tests are opt-in: built and installed, never registered with CTest (they start
  # a physical camera through CameraManager and the installed RealSense backend plugin).
  ament_auto_add_executable(realsense_hardware_ipc_test test/src/realsense_hardware_ipc_test.cpp)
  target_link_libraries(realsense_hardware_ipc_test camera_node)
  ament_auto_add_executable(realsense_data_hardware_test
    test/src/realsense_data_hardware_test.cpp)
  target_link_libraries(realsense_data_hardware_test camera_node)

  # TestNode: subscribes to a camera topic and prints fps / latency (launch with
  # enable_test_node:=true).
  ament_auto_add_library(${PROJECT_NAME}_test SHARED
    test/src/camera_test.cpp
  )
  rclcpp_components_register_nodes(${PROJECT_NAME}_test
    PLUGIN "qrb_ros::camera::TestNode"
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config launch)
