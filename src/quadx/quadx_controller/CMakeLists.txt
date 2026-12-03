cmake_minimum_required(VERSION 3.8)
project(quadx_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install Python scripts
install(PROGRAMS
  scripts/robot_controller_gazebo.py
  scripts/cmd_vel_pub.py
  scripts/QuadrupedOdometryNode.py
  scripts/joy_mode_cycler.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python modules (directories)
install(DIRECTORY
  scripts/RobotController
  scripts/InverseKinematics
  scripts/ForwardKinematics
  scripts/RoboticsUtilities
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
