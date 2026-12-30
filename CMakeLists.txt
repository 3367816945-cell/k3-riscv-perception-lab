cmake_minimum_required(VERSION 3.16)
project(k3_riscv_perception_lab LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(K3_ENABLE_RVA23 "Enable SpacemiT K3 X100 RV64GCV + RVA23 ISA extensions" ON)

add_library(k3_lio INTERFACE)
target_include_directories(k3_lio INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(k3_lio INTERFACE Threads::Threads)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64" AND K3_ENABLE_RVA23)
  target_compile_options(k3_lio INTERFACE
    -O3 -march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond
  )
else()
  target_compile_options(k3_lio INTERFACE -O3)
endif()

# Main LIO / ES-IEKF / Live UDP engine
add_executable(vgicp_probe src/vgicp_probe.cpp)
target_include_directories(vgicp_probe PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/Livox-SDK2/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(vgicp_probe PRIVATE k3_lio)

# Standalone RVV 1.0 & VoxelBlockMap numerical equivalence test + micro-benchmark
add_executable(rvv_kernel_bench tools/rvv_kernel_bench.cpp)
target_link_libraries(rvv_kernel_bench PRIVATE k3_lio)

# SpacemiT K3 X100 hardware micro-characterization probe (Linux)
if(UNIX)
  add_executable(k3_uarch_probe tools/k3_uarch_probe.cpp)
  target_link_libraries(k3_uarch_probe PRIVATE k3_lio)
endif()

enable_testing()
add_test(NAME rvv_kernel_equivalence COMMAND rvv_kernel_bench)
