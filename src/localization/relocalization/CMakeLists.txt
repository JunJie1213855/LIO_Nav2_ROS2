cmake_minimum_required(VERSION 3.22)
project(relocalization LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED CONFIG)
find_package(TBB REQUIRED CONFIG)
find_package(robin REQUIRED CONFIG)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(PCL REQUIRED COMPONENTS common io filters registration)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)

add_subdirectory(third_party/kiss-matcher)
add_subdirectory(third_party/small_gicp)

add_library(relocalization_component SHARED
  src/global_relocalization_node.cc
  src/registration.cc
)
target_include_directories(relocalization_component PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(relocalization_component
  ${PCL_LIBRARIES}
  kiss_matcher::kiss_matcher_core
  small_gicp::small_gicp
  OpenMP::OpenMP_CXX
)
ament_target_dependencies(relocalization_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_eigen
  pcl_conversions
)
rclcpp_components_register_node(relocalization_component
  PLUGIN "global_kiss_matcher_relocalization::GlobalKissMatcherRelocalizationNode"
  EXECUTABLE global_relocalization_node
)

install(TARGETS relocalization_component LIBRARY DESTINATION lib)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
