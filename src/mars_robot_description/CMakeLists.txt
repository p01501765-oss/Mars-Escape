cmake_minimum_required(VERSION 3.8)
project(mars_robot_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/foot_contacts.py
  scripts/arm_command_guard.py
  scripts/arm_motion_test.py
  scripts/sample_grasp.py
  scripts/start_controllers.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
