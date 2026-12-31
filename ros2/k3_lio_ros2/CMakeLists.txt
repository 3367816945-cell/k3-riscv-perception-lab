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

set(K3_TARGET "auto" CACHE STRING "RISC-V target profile: auto, k3, k1, or generic")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64")
  set(_resolved_target "${K3_TARGET}")
  if(_resolved_target STREQUAL "auto")
    if(EXISTS "/proc/cpuinfo")
      file(READ "/proc/cpuinfo" _cpuinfo_txt)
      if(_cpuinfo_txt MATCHES "zfa")
        set(_resolved_target "k3")
      elseif(_cpuinfo_txt MATCHES "zba")
        set(_resolved_target "k1")
      else()
        set(_resolved_target "generic")
      endif()
    else()
      set(_resolved_target "k3")
    endif()
  endif()
  if(_resolved_target STREQUAL "k3")
    set(_rv_march "rv64gcv_zba_zbb_zbc_zbs_zfa_zicond")
  elseif(_resolved_target STREQUAL "k1")
    set(_rv_march "rv64gcv_zba_zbb_zbc_zbs_zicond")
  else()
    set(_rv_march "rv64gcv")
  endif()
  message(STATUS "k3_lio_ros2 RISC-V target profile: ${_resolved_target} (-march=${_rv_march})")
  target_compile_options(k3_lio_node PRIVATE -O3 -march=${_rv_march})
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
