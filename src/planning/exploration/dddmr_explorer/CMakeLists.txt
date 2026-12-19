cmake_minimum_required(VERSION 3.16)
project(dddmr_explorer)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(dddmr_local_planner REQUIRED)
find_package(PCL REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  builtin_interfaces
  action_msgs
  pcl_conversions
  dddmr_local_planner
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetKeyFrameCloud.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs action_msgs nav_msgs sensor_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(include ${PCL_INCLUDE_DIRS})

add_library(camera_frustum SHARED
  src/camera_frustum.cpp
)

target_link_libraries(camera_frustum
  ${PCL_LIBRARIES}
)

ament_target_dependencies(camera_frustum
  ${dependencies}
)

add_library(dddmr_explorer_core SHARED
  src/dddmr_explorer.cpp
)

target_link_libraries(dddmr_explorer_core
  ${PCL_LIBRARIES}
  camera_frustum
)

ament_target_dependencies(dddmr_explorer_core
  ${dependencies}
)

add_executable(dddmr_explorer_node
  src/main.cpp
)

target_link_libraries(dddmr_explorer_node 
  dddmr_explorer_core
)

ament_target_dependencies(dddmr_explorer_node
  ${dependencies}
)
target_link_libraries(camera_frustum "${cpp_typesupport_target}")
target_link_libraries(dddmr_explorer_core "${cpp_typesupport_target}")
target_link_libraries(dddmr_explorer_node "${cpp_typesupport_target}")

# Export code libraries together with the rosidl interface targets.
foreach(library IN ITEMS camera_frustum dddmr_explorer_core)
  target_include_directories(${library} PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
  )
endforeach()

install(TARGETS
  camera_frustum
  dddmr_explorer_core
  EXPORT dddmr_explorer_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
install(TARGETS
  dddmr_explorer_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_targets(dddmr_explorer_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} rosidl_default_runtime PCL)
ament_package()
