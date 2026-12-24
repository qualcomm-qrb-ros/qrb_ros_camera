# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
# Run separate CMake builds and consume their installed exports, not in-tree aliases.
cmake_minimum_required(VERSION 3.16)

function(run)
  execute_process(COMMAND ${ARGV} RESULT_VARIABLE result)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "Package contract command failed (${result}): ${ARGV}")
  endif()
endfunction()

set(common_args
  "-DCMAKE_CXX_COMPILER=${CXX_COMPILER}"
  "-Dament_cmake_DIR=${AMENT_CMAKE_DIR}"
  "-Dplugin_discovery_DIR=${PLUGIN_DISCOVERY_DIR}"
  "-Dcamera_interface_DIR=${INTERFACE_DIR}"
  "-DPython3_EXECUTABLE=${PYTHON_EXECUTABLE}"
  "-DCMAKE_INSTALL_LIBDIR=lib"
  "-DBUILD_TESTING=OFF")
if(TOOLCHAIN_FILE)
  list(APPEND common_args "-DCMAKE_TOOLCHAIN_FILE=${TOOLCHAIN_FILE}")
endif()

set(backend_prefix "${WORK_DIR}/backend-prefix")
set(manager_prefix "${WORK_DIR}/manager-prefix")

# Use the installed dependency, not sibling sources: this also works when Debian builds
# qrb_camera from its own source package with camera_interface already installed.
# The standalone backend's CMake finds only the interface and plugin_discovery.
run("${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_LIST_DIR}/backend" -B "${WORK_DIR}/backend-build"
  ${common_args} "-DCMAKE_INSTALL_PREFIX=${backend_prefix}")
run("${CMAKE_COMMAND}" --build "${WORK_DIR}/backend-build")
run("${CMAKE_COMMAND}" --install "${WORK_DIR}/backend-build")

run("${CMAKE_COMMAND}" --install "${MANAGER_BUILD_DIR}" --prefix "${manager_prefix}")
run("${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_LIST_DIR}/consumer" -B "${WORK_DIR}/consumer-build"
  ${common_args} "-Dqrb_camera_DIR=${manager_prefix}/share/qrb_camera/cmake")
run("${CMAKE_COMMAND}" --build "${WORK_DIR}/consumer-build")

file(MAKE_DIRECTORY "${WORK_DIR}/empty-config")
# Avoid user plugin/config overrides; preserve system library paths for dependencies.
run("${CMAKE_COMMAND}" -E env
  "PLUGIN_DISCOVERY_PATH=" "PLUGIN_DISCOVERY_BACKEND_CAMERA="
  "PLUGIN_DISCOVERY_CONFIG_PATH=${WORK_DIR}/empty-config"
  "AMENT_PREFIX_PATH=${backend_prefix}"
  "CMAKE_PREFIX_PATH=" "COLCON_PREFIX_PATH="
  "LD_LIBRARY_PATH=${manager_prefix}/lib:${PLUGIN_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}"
  "${WORK_DIR}/consumer-build/contract_consumer")
