cmake_minimum_required(VERSION 3.8)
project(k3_sensor_probe)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(cloud_publisher src/cloud_publisher.cpp)
ament_target_dependencies(cloud_publisher rclcpp sensor_msgs)

add_executable(cloud_subscriber src/cloud_subscriber.cpp)
ament_target_dependencies(cloud_subscriber rclcpp sensor_msgs)

install(TARGETS cloud_publisher cloud_subscriber
  DESTINATION lib/${PROJECT_NAME})

ament_package()

