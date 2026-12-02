cmake_minimum_required(VERSION 3.16)
project(k3_pointcloud_pipeline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_path(PCL_INCLUDE_DIR
  NAMES pcl/point_types.h
  PATHS /usr/include/pcl-1.14 /usr/include/pcl-1.12
        /opt/k3-pcl/usr/include/pcl-1.12
        ${PCL_DEV_STAGE}/usr/include/pcl-1.12)
find_path(FLANN_INCLUDE_DIR
  NAMES flann/flann.hpp
  PATHS /usr/include /opt/k3-pcl/usr/include
        ${PCL_DEV_STAGE}/usr/include)
find_path(EIGEN_INCLUDE_DIR NAMES Eigen/Core
  PATHS /usr/include/eigen3 ${PCL_DEV_STAGE}/usr/include/eigen3)

foreach(pcl_component common filters kdtree features search octree sample_consensus segmentation ml)
  find_library(PCL_${pcl_component}_LIBRARY
    NAMES pcl_${pcl_component} pcl_${pcl_component}.so.1.12
    PATHS
      /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}
      /usr/lib/x86_64-linux-gnu
      /usr/lib/riscv64-linux-gnu
      ${PCL_DEV_STAGE}/usr/lib/x86_64-linux-gnu
      ${PCL_DEV_STAGE}/usr/lib/riscv64-linux-gnu)
  if(NOT PCL_${pcl_component}_LIBRARY)
    foreach(_runtime_dir
        "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}"
        /usr/lib/x86_64-linux-gnu
        /usr/lib/riscv64-linux-gnu)
      file(GLOB _runtime_candidates
        "${_runtime_dir}/libpcl_${pcl_component}.so.*.*")
      if(_runtime_candidates)
        list(GET _runtime_candidates 0 PCL_${pcl_component}_LIBRARY)
        break()
      endif()
    endforeach()
  endif()
  if(NOT PCL_${pcl_component}_LIBRARY AND PCL_DEV_STAGE)
    file(GLOB _pcl_candidates
      "/usr/lib/*/libpcl_${pcl_component}.so.*.*"
      "${PCL_DEV_STAGE}/usr/lib/*/libpcl_${pcl_component}.so")
    if(_pcl_candidates)
      list(GET _pcl_candidates 0 PCL_${pcl_component}_LIBRARY)
    endif()
  endif()
  if(NOT PCL_${pcl_component}_LIBRARY)
    message(FATAL_ERROR "Missing PCL runtime library pcl_${pcl_component}")
  endif()
endforeach()
find_library(FLANN_LIBRARY
  NAMES flann_cpp flann_cpp.so.1.9
  PATHS
    /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}
    /usr/lib/x86_64-linux-gnu
    /usr/lib/riscv64-linux-gnu
    ${PCL_DEV_STAGE}/usr/lib/x86_64-linux-gnu
    ${PCL_DEV_STAGE}/usr/lib/riscv64-linux-gnu)
if(NOT FLANN_LIBRARY)
  foreach(_runtime_dir
      "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}"
      /usr/lib/x86_64-linux-gnu
      /usr/lib/riscv64-linux-gnu)
    file(GLOB _runtime_flann_candidates
      "${_runtime_dir}/libflann_cpp.so.*.*")
    if(_runtime_flann_candidates)
      list(GET _runtime_flann_candidates 0 FLANN_LIBRARY)
      break()
    endif()
  endforeach()
endif()
if(NOT FLANN_LIBRARY AND PCL_DEV_STAGE)
  file(GLOB _flann_candidates
    "/usr/lib/*/libflann_cpp.so.*.*"
    "${PCL_DEV_STAGE}/usr/lib/*/libflann_cpp.so")
  if(_flann_candidates)
    list(GET _flann_candidates 0 FLANN_LIBRARY)
  endif()
endif()

if(NOT PCL_INCLUDE_DIR OR NOT FLANN_INCLUDE_DIR OR NOT EIGEN_INCLUDE_DIR OR
   NOT FLANN_LIBRARY)
  message(FATAL_ERROR "Missing PCL or FLANN headers/libraries")
endif()

add_executable(pointcloud_pipeline pointcloud_pipeline.cpp)
target_include_directories(pointcloud_pipeline PRIVATE
  ${PCL_INCLUDE_DIR} ${FLANN_INCLUDE_DIR} ${EIGEN_INCLUDE_DIR})
target_link_libraries(pointcloud_pipeline PRIVATE
  ${PCL_common_LIBRARY}
  ${PCL_filters_LIBRARY}
  ${PCL_kdtree_LIBRARY}
  ${PCL_features_LIBRARY}
  ${PCL_search_LIBRARY}
  ${PCL_octree_LIBRARY}
  ${PCL_sample_consensus_LIBRARY}
  ${FLANN_LIBRARY})

install(TARGETS pointcloud_pipeline RUNTIME DESTINATION bin)

add_executable(obstacle_segmenter obstacle_segmenter.cpp)
target_include_directories(obstacle_segmenter PRIVATE
  ${PCL_INCLUDE_DIR} ${FLANN_INCLUDE_DIR} ${EIGEN_INCLUDE_DIR})
target_link_libraries(obstacle_segmenter PRIVATE
  ${PCL_common_LIBRARY}
  ${PCL_filters_LIBRARY}
  ${PCL_kdtree_LIBRARY}
  ${PCL_features_LIBRARY}
  ${PCL_search_LIBRARY}
  ${PCL_octree_LIBRARY}
  ${PCL_sample_consensus_LIBRARY}
  ${PCL_segmentation_LIBRARY}
  ${PCL_ml_LIBRARY}
  ${FLANN_LIBRARY})

install(TARGETS obstacle_segmenter RUNTIME DESTINATION bin)


