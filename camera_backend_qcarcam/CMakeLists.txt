# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(camera_backend_qcarcam VERSION 3.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(camera_interface 3.1 REQUIRED)
find_package(plugin_discovery 0.3 REQUIRED)
find_package(Threads REQUIRED)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# This package depends only on the camera contract, registration and its own SDK.
find_path(QCARCAM_INCLUDE_DIR qcarcam.h PATH_SUFFIXES qcarcam qcx camera-qcx)
find_library(QCX_CLIENT_LIB qcxclient)
find_library(QCX_OSAL_LIB qcxosal)
include(CheckIncludeFileCXX)
if(NOT QCARCAM_INCLUDE_DIR)
  check_include_file_cxx(qcarcam.h QCARCAM_H_IN_DEFAULT_PATH)
  if(QCARCAM_H_IN_DEFAULT_PATH)
    set(QCARCAM_INCLUDE_DIR "")
  endif()
endif()
if((NOT QCARCAM_INCLUDE_DIR AND NOT QCARCAM_H_IN_DEFAULT_PATH)
    OR NOT QCX_CLIENT_LIB OR NOT QCX_OSAL_LIB)
  message(FATAL_ERROR "QCarCam SDK not found (qcarcam.h: ${QCARCAM_INCLUDE_DIR}; "
    "qcxclient: ${QCX_CLIENT_LIB}; qcxosal: ${QCX_OSAL_LIB}). Install the SDK or omit "
    "camera_backend_qcarcam from the build. For a non-standard header location pass "
    "-DQCARCAM_INCLUDE_DIR=<dir>.")
endif()
if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm)")
  message(WARNING "camera backend 'qcarcam': QTimer timestamps need an ARM target "
    "(CMAKE_SYSTEM_PROCESSOR is ${CMAKE_SYSTEM_PROCESSOR})")
endif()

add_library(camera_backend_qcarcam SHARED
  src/qcarcam_backend.cpp
  src/qcarcam_camera.cpp
  src/qcarcam_stream.cpp)
target_include_directories(camera_backend_qcarcam PRIVATE src ${QCARCAM_INCLUDE_DIR})
target_link_libraries(camera_backend_qcarcam PRIVATE
  camera_interface::camera_interface ${QCX_CLIENT_LIB} ${QCX_OSAL_LIB} Threads::Threads)
target_compile_options(camera_backend_qcarcam PRIVATE -Wall -Wextra -Wpedantic)
plugin_discovery_add_plugin(
  TARGET camera_backend_qcarcam
  DOMAIN camera
  NAME camera/QCarCamCamera
  CLASS qrb_camera::QCarCamBackend
  BASE qrb_camera::ICameraBackend
  BACKEND qcarcam
  ORIGIN qcom)

ament_package()
