# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# CameraManager tests on fake backends. Nothing here is installed.

set(fake_backend_dir ${CMAKE_CURRENT_BINARY_DIR}/fake_backends)

add_library(qrb_camera_fake_events SHARED fake_events.cpp)

# fake_backend(<class> <backend name> <default camera ids> [extra compile definitions...])
set(fake_backend_targets "")
function(fake_backend cls backend devices)
  set(target fake_backend_${cls})
  string(TOUPPER "${backend}" upper)
  add_library(${target} SHARED fake_backend.cpp)
  target_compile_definitions(${target} PRIVATE
    FAKE_CLASS=${cls} "FAKE_BACKEND=\"${backend}\"" "FAKE_UPPER=\"${upper}\""
    "FAKE_DEVICES=\"${devices}\"" ${ARGN})
  target_link_libraries(${target} PRIVATE
    camera_interface plugin_discovery::plugin_discovery qrb_camera_fake_events)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(${target} PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${fake_backend_dir})
  set(fake_backend_targets ${fake_backend_targets} ${target} PARENT_SCOPE)
endfunction()

fake_backend(FakeA fake_a "0,1")
fake_backend(FakeB fake_b "5")
fake_backend(FakeAny fake_any "0")
# Built with another ABI tag: plugin_discovery must refuse it before creating any object.
fake_backend(FakeAbi fake_abi "0" "PLUGIN_DISCOVERY_ABI_TAG=\"fake-abi\"")
fake_backend(FakeOld fake_old "0" FAKE_INTERFACE_MAJOR=1)

add_executable(camera_manager_test camera_manager_test.cpp)
target_link_libraries(camera_manager_test PRIVATE qrb_camera qrb_camera_fake_events)
target_compile_definitions(camera_manager_test PRIVATE FAKE_BACKEND_DIR="${fake_backend_dir}")
target_compile_options(camera_manager_test PRIVATE -Wall -Wextra -Wpedantic)
add_dependencies(camera_manager_test ${fake_backend_targets})

add_test(NAME camera_manager_test COMMAND camera_manager_test)

# Loaded only through a scratch manifest; never link the plugin into either test host.
add_library(owned_backend SHARED owned_backend.cpp)
target_link_libraries(owned_backend PRIVATE qrb_camera)
target_compile_options(owned_backend PRIVATE -Wall -Wextra -Wpedantic
  $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
set_target_properties(owned_backend PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${fake_backend_dir})

add_executable(plugin_ownership_test plugin_ownership_test.cpp)
target_link_libraries(plugin_ownership_test PRIVATE qrb_camera ${CMAKE_DL_LIBS})
target_compile_definitions(plugin_ownership_test PRIVATE
  OWNED_BACKEND_LIBRARY="$<TARGET_FILE:owned_backend>")
target_compile_options(plugin_ownership_test PRIVATE -Wall -Wextra -Wpedantic)
add_dependencies(plugin_ownership_test owned_backend)
add_test(NAME plugin_ownership_test COMMAND plugin_ownership_test)
set_tests_properties(plugin_ownership_test PROPERTIES SKIP_RETURN_CODE 77)
