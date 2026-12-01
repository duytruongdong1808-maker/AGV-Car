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
project(vehicle_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS
    scripts/readiness_gate.py
    scripts/twist_to_stamped.py
    scripts/validate_twist_mux.py
    scripts/rviz_operator_preview_mock.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES scripts/readiness_policy.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_robot_mapping_launch
    test/test_robot_mapping_launch.py
  )
  ament_add_pytest_test(
    test_runtime_topology_launch
    test/test_runtime_topology_launch.py
  )
  ament_add_pytest_test(
    test_runtime_control_center_launch
    test/test_runtime_control_center_launch.py
  )
  ament_add_pytest_test(
    test_rviz_operator_preview_contract
    test/test_rviz_operator_preview_contract.py
  )
  ament_add_pytest_test(
    test_bringup_validation
    test/test_bringup_validation.py
  )
  ament_add_pytest_test(
    test_readiness_policy
    test/test_readiness_policy.py
  )
  ament_add_pytest_test(
    test_twist_to_stamped
    test/test_twist_to_stamped.py
  )
  ament_add_pytest_test(
    test_validate_twist_mux
    test/test_validate_twist_mux.py
  )
endif()

ament_package()
