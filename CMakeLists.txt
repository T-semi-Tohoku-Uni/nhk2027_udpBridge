cmake_minimum_required(VERSION 3.8)
project(udp_joy_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 1. 分割した src/udp_receiver.cpp を追加
add_executable(udp_joy_node
  src/udp_joy_node.cpp
  src/udp_receiver.cpp
)

# 2. include/udp_joy_bridge/udp_receiver.hpp を読み込めるようにする
target_include_directories(udp_joy_node PRIVATE include)

ament_target_dependencies(udp_joy_node
  rclcpp
  geometry_msgs
  std_msgs
)

install(TARGETS
  udp_joy_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()