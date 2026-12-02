cmake_minimum_required(VERSION 3.8)
project(mars_arm_description)

find_package(ament_cmake REQUIRED)

# 安装模型、启动文件和 RViz 配置
install(
  DIRECTORY urdf launch rviz meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
