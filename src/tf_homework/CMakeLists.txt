cmake_minimum_required(VERSION 3.8)
project(tf_homework)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)

# 第 1 题：静态广播 base_link -> laser
add_executable(static_tf_broadcaster src/static_tf_broadcaster.cpp)
ament_target_dependencies(
  static_tf_broadcaster
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

# 第 2 题：动态广播 world -> turtle1
add_executable(dynamic_tf_broadcaster src/dynamic_tf_broadcaster.cpp)
ament_target_dependencies(
  dynamic_tf_broadcaster
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
  turtlesim
)

# 第 3 题：监听 base_link -> laser
add_executable(tf_listener src/tf_listener.cpp)
ament_target_dependencies(
  tf_listener
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

install(
  TARGETS
    static_tf_broadcaster
    dynamic_tf_broadcaster
    tf_listener
  DESTINATION lib/${PROJECT_NAME}
)

# launch 文件
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
