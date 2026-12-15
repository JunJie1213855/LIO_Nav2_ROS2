cmake_minimum_required(VERSION 3.16)
project(small_gicp LANGUAGES CXX)

include(GNUInstallDirs)
find_package(Eigen3 3.3 REQUIRED CONFIG)
find_package(OpenMP REQUIRED COMPONENTS CXX)

add_library(small_gicp INTERFACE)
add_library(small_gicp::small_gicp ALIAS small_gicp)
target_compile_features(small_gicp INTERFACE cxx_std_17)
target_include_directories(small_gicp SYSTEM INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(small_gicp INTERFACE Eigen3::Eigen OpenMP::OpenMP_CXX)
