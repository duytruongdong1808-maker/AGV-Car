cmake_minimum_required(VERSION 3.8)
project(vehicle_navigation)
find_package(ament_cmake REQUIRED)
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
endif()

ament_package()
