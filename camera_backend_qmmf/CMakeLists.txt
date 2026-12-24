# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(camera_backend_qmmf VERSION 3.0.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(camera_interface 3.0 REQUIRED)
find_package(plugin_discovery 0.3 REQUIRED)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# This package is selected only on builds with the QMMF SDK. Never silently install an
# empty backend package. No dependency on CameraManager or on any other backend.
find_path(QMMF_INCLUDE_DIR qmmf-sdk/qmmf_recorder.h)
set(qmmf_libs "")
set(qmmf_missing "")
foreach(lib camera_metadata qmmf_recorder_client qmmf_camera_metadata qmmf_utils)
  find_library(QMMF_LIB_${lib} ${lib})
  if(QMMF_LIB_${lib})
    list(APPEND qmmf_libs ${QMMF_LIB_${lib}})
  else()
    list(APPEND qmmf_missing ${lib})
  endif()
endforeach()

# Accept SDK headers provided by the toolchain's compiler include path too.
include(CheckIncludeFileCXX)
if(NOT QMMF_INCLUDE_DIR)
  check_include_file_cxx(qmmf-sdk/qmmf_recorder.h QMMF_H_IN_DEFAULT_PATH)
  if(QMMF_H_IN_DEFAULT_PATH)
    set(QMMF_INCLUDE_DIR "")
  endif()
endif()
if((NOT QMMF_INCLUDE_DIR AND NOT QMMF_H_IN_DEFAULT_PATH) OR qmmf_missing)
  message(FATAL_ERROR "QMMF SDK not found (qmmf-sdk/qmmf_recorder.h: ${QMMF_INCLUDE_DIR}; "
    "missing libraries: ${qmmf_missing}). Install the SDK or omit camera_backend_qmmf "
    "from the build. For a non-standard header location pass -DQMMF_INCLUDE_DIR=<dir>.")
endif()

add_library(camera_backend_qmmf SHARED
  src/qmmf_backend.cpp
  src/qmmf_camera.cpp
  src/qmmf_frame.cpp
  src/qmmf_stream.cpp)
target_include_directories(camera_backend_qmmf PRIVATE src ${QMMF_INCLUDE_DIR})
target_link_libraries(camera_backend_qmmf PRIVATE
  camera_interface::camera_interface ${qmmf_libs})
target_compile_options(camera_backend_qmmf PRIVATE -Wall -Wextra -Wpedantic)
plugin_discovery_add_plugin(
  TARGET camera_backend_qmmf
  DOMAIN camera
  NAME camera/QMMFCamera
  CLASS qrb_camera::QMMFBackend
  BASE qrb_camera::ICameraBackend
  BACKEND qmmf
  ORIGIN qcom
  CAPABILITIES unlisted_ids)

# Plugins are discovered through manifests, not exported as link targets.
ament_package()
