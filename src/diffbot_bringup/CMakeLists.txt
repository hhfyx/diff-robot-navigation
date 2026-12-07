cmake_minimum_required(VERSION 3.8)
project(diffbot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# 地图后处理脚本：ros2 run diffbot_bringup map_postprocess.py
install(PROGRAMS scripts/map_postprocess.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
