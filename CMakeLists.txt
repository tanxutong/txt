cmake_minimum_required(VERSION 3.10)
project(cluster_metrics LANGUAGES CXX)

find_package(PCL 1.8.1 REQUIRED COMPONENTS common)

add_library(cluster_metrics STATIC src/cluster_metrics.cpp)

target_include_directories(cluster_metrics
  PUBLIC
    ${PCL_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

target_link_libraries(cluster_metrics
  PUBLIC
    ${PCL_LIBRARIES})

add_definitions(${PCL_DEFINITIONS})

set_target_properties(cluster_metrics PROPERTIES
  CXX_STANDARD 14
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF)
