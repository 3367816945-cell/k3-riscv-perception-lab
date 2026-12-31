cmake_minimum_required(VERSION 3.16)
project(k3_riscv_perception_lab LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(K3_TARGET "auto" CACHE STRING "RISC-V target profile: auto, k3, k1, or generic")
set_property(CACHE K3_TARGET PROPERTY STRINGS auto k3 k1 generic)
option(K3_ENABLE_RVA23 "Enable SpacemiT RISC-V RVV 1.0 + bitmanip ISA extensions" ON)

add_library(k3_lio INTERFACE)
target_include_directories(k3_lio INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(k3_lio INTERFACE Threads::Threads)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64" AND K3_ENABLE_RVA23)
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
  message(STATUS "k3_lio RISC-V target profile: ${_resolved_target} (-march=${_rv_march})")
  target_compile_options(k3_lio INTERFACE -O3 -march=${_rv_march})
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
