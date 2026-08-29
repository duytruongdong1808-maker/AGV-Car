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
ament_package()
