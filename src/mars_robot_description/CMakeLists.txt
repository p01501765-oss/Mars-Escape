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
  scripts/run_mission_demo.py
  scripts/run_stair_demo.py
  scripts/run_me332_navigation.py
  scripts/run_me332_chain.py
  scripts/me332_action.py
  scripts/target_detection.py
  scripts/sim_localization.py
  scripts/start_controllers.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
