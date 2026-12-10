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
project(vehicle_rviz_control)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vehicle_operator_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(${PROJECT_NAME} SHARED
  include/vehicle_rviz_control/operator_panel.hpp
  include/vehicle_rviz_control/guarded_nav_goal_tool.hpp
  src/operator_panel.cpp
  src/guarded_nav_goal_tool.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs pluginlib rclcpp rviz_common rviz_default_plugins std_msgs vehicle_operator_interfaces
  visualization_msgs
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  geometry_msgs pluginlib rclcpp rviz_common rviz_default_plugins std_msgs vehicle_operator_interfaces
  visualization_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(test_start_sequence test/start_sequence_test.cpp)
  target_include_directories(test_start_sequence PRIVATE include)
  target_compile_features(test_start_sequence PRIVATE cxx_std_17)
  ament_add_test(rviz_start_sequence
    COMMAND $<TARGET_FILE:test_start_sequence>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  add_executable(test_operator_handoff test/operator_handoff_test.cpp)
  target_link_libraries(test_operator_handoff vehicle_rviz_control Qt5::Widgets)
  ament_target_dependencies(test_operator_handoff
    geometry_msgs rclcpp rviz_common std_msgs vehicle_operator_interfaces visualization_msgs)
  ament_add_test(rviz_operator_handoff
    COMMAND $<TARGET_FILE:test_operator_handoff>
    APPEND_ENV QT_QPA_PLATFORM=offscreen ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
endif()

ament_package()
