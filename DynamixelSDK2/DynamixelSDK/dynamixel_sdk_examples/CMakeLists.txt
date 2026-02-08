cmake_minimum_required(VERSION 3.8)
project(dynamixel_sdk_examples)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(dynamixel_sdk REQUIRED)

add_executable(read_write_node src/read_write_node.cpp)

ament_target_dependencies(read_write_node
  rclcpp
  geometry_msgs
  dynamixel_sdk
)

install(TARGETS
  read_write_node
  DESTINATION lib/${PROJECT_NAME}
)

include_directories(include)

ament_package()

