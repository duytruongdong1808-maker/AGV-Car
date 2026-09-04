cmake_minimum_required(VERSION 3.8)
project(vehicle_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS
    scripts/readiness_gate.py
    scripts/twist_to_stamped.py
    scripts/validate_twist_mux.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_bringup_validation
    test/test_bringup_validation.py
  )
  ament_add_pytest_test(
    test_twist_to_stamped
    test/test_twist_to_stamped.py
  )
endif()

ament_package()
