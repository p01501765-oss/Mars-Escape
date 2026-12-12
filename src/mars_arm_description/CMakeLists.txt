cmake_minimum_required(VERSION 3.8)
project(mars_arm_description)

find_package(ament_cmake REQUIRED)

# 安装仓库中实际提供的模型和启动文件
install(
  DIRECTORY urdf launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
