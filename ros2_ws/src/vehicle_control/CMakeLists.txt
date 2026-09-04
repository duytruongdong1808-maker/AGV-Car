# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.8)
project(vehicle_control)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(ROBOT_PARAMS_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot/robot_params.yaml")
set(CONTROLLER_TEMPLATE "${CMAKE_CURRENT_SOURCE_DIR}/config/mecanum_controllers.yaml.in")
set(GENERATED_CONTROLLER_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/mecanum_controllers.yaml")

# The source file is outside this package so every consumer can share it. Tell
# CMake to reconfigure when it changes, then render the controller-only sum at
# build time because ROS parameter YAML has no arithmetic expression syntax.
set_property(
  DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${ROBOT_PARAMS_FILE}"
    "${CONTROLLER_TEMPLATE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_controller_config.py"
)
execute_process(
  COMMAND
    "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_controller_config.py"
    --params "${ROBOT_PARAMS_FILE}"
    --template "${CONTROLLER_TEMPLATE}"
    --output "${GENERATED_CONTROLLER_CONFIG}"
  RESULT_VARIABLE GENERATE_RESULT
  ERROR_VARIABLE GENERATE_ERROR
)
if(NOT GENERATE_RESULT EQUAL 0)
  message(FATAL_ERROR "Could not generate mecanum controller config: ${GENERATE_ERROR}")
endif()

install(
  FILES "${GENERATED_CONTROLLER_CONFIG}"
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_robot_params
    test/test_robot_params.py
  )
endif()

ament_package()
