# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(camera_contract_consumer LANGUAGES CXX)
find_package(qrb_camera 3.1 REQUIRED)

# Consumers find only the manager; its exported dependency supplies the camera types.
add_executable(contract_consumer main.cpp)
target_link_libraries(contract_consumer PRIVATE qrb_camera::qrb_camera)
