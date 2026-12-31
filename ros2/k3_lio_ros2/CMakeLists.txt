cmake_minimum_required(VERSION 3.16)
project(k3_lio_ros2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(k3_lio_node src/k3_lio_node.cpp)

target_include_directories(k3_lio_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../include
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64")
  target_compile_options(k3_lio_node PRIVATE
    -O3 -march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond
  )
else()
  target_compile_options(k3_lio_node PRIVATE -O3)
endif()

ament_target_dependencies(k3_lio_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
)

install(TARGETS k3_lio_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
