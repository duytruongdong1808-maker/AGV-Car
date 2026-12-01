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
project(vehicle_description)
find_package(ament_cmake REQUIRED)

# The installed copy is the path xacro resolves at runtime. Reconfigure when
# the repository-level source changes so a rebuild cannot leave it stale.
set_property(
  DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot/robot_params.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot/mecanum_wheels.yaml"
)
install(
  DIRECTORY urdf meshes
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES
    ../../../config/robot/robot_params.yaml
    ../../../config/robot/mecanum_wheels.yaml
  DESTINATION share/${PROJECT_NAME}/config/robot
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_xacro_robot_params
    test/test_xacro_robot_params.py
  )
endif()

ament_package()
