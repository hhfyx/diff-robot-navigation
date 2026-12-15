cmake_minimum_required(VERSION 3.8)
project(pathtrack_nav2 CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 QUIET)
if(NOT Eigen3_FOUND)
  find_package(eigen3_cmake_module REQUIRED)
  find_package(Eigen3 REQUIRED)
endif()

set(COMMON_DEPS
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  angles
  pluginlib
)

# 纯数学核心：不依赖 ROS，供插件与离线一致性对照工具共用
add_library(pathtrack_bspline SHARED src/bspline_fit.cpp)
target_include_directories(pathtrack_bspline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(pathtrack_bspline ${COMMON_DEPS})

# 两个 nav2_core 插件
add_library(pathtrack_nav2_plugins SHARED
  src/bspline_smoother.cpp
  src/pure_pursuit_controller.cpp)
target_include_directories(pathtrack_nav2_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(pathtrack_nav2_plugins pathtrack_bspline)
ament_target_dependencies(pathtrack_nav2_plugins ${COMMON_DEPS})
target_compile_definitions(pathtrack_nav2_plugins PUBLIC
  "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# 离线对照工具：读取折线 CSV，按同一组 lambda 候选输出平滑结果
add_executable(bspline_offline tools/bspline_offline.cpp)
target_link_libraries(bspline_offline pathtrack_bspline)

install(TARGETS pathtrack_bspline pathtrack_nav2_plugins bspline_offline
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(pathtrack_bspline pathtrack_nav2_plugins)
ament_export_dependencies(${COMMON_DEPS})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

ament_package()
