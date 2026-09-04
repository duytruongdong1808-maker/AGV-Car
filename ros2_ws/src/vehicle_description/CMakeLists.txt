cmake_minimum_required(VERSION 3.8)
project(vehicle_description)
find_package(ament_cmake REQUIRED)

# The installed copy is the path xacro resolves at runtime. Reconfigure when
# the repository-level source changes so a rebuild cannot leave it stale.
set_property(
  DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot/robot_params.yaml"
)
install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})
install(
  FILES
    ../../../config/robot/robot_params.yaml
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
