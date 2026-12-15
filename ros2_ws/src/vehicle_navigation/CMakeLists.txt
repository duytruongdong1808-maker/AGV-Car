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
project(vehicle_navigation)
find_package(ament_cmake REQUIRED)
find_package(nav2_collision_monitor 1.3.14 EXACT REQUIRED)
find_package(vehicle_operator_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
add_library(vehicle_velocity_source_reader SHARED src/velocity_source_reader.cpp)
ament_target_dependencies(vehicle_velocity_source_reader
  rclcpp geometry_msgs vehicle_operator_interfaces)
install(TARGETS vehicle_velocity_source_reader LIBRARY DESTINATION lib)

find_package(nav2_velocity_smoother REQUIRED)
add_executable(guarded_velocity_smoother src/guarded_velocity_smoother.cpp)
ament_target_dependencies(guarded_velocity_smoother nav2_velocity_smoother rclcpp geometry_msgs
  vehicle_operator_interfaces)
install(TARGETS guarded_velocity_smoother DESTINATION lib/${PROJECT_NAME})
add_executable(guarded_collision_monitor src/guarded_collision_monitor.cpp)
ament_target_dependencies(guarded_collision_monitor
  nav2_collision_monitor rclcpp vehicle_operator_interfaces)
install(TARGETS guarded_collision_monitor DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch maps rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_use_sim_time
    test/test_use_sim_time.py
  )
  ament_add_pytest_test(
    test_map_world_consistency
    test/test_map_world_consistency.py
  )
  ament_add_pytest_test(
    test_rviz_configuration
    test/test_rviz_configuration.py
  )
  ament_add_pytest_test(
    test_rviz_operator_panel
    test/test_rviz_operator_panel.py
  )
endif()

ament_package()
