cmake_minimum_required(VERSION 3.16)
project(dddmr_global_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pluginlib REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(angles REQUIRED)
find_package(action_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  std_srvs
  sensor_msgs
  visualization_msgs
  nav_msgs
  geometry_msgs
  builtin_interfaces
  message_filters
  tf2_ros
  tf2
  tf2_geometry_msgs
  tf2_eigen
  pluginlib
  pcl_conversions
  angles
  action_msgs
  cv_bridge
  image_geometry
  laser_geometry
  tf2_sensor_msgs
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/GetPlan.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs action_msgs nav_msgs sensor_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(SYSTEM third_party/small_gicp/include)
include_directories(include perception/include ${PCL_INCLUDE_DIRS} ${OpenMP_CXX_INCLUDE_DIRS})

add_library(shared_data_sensor SHARED
  perception/src/shared_data.cpp
  perception/src/graph/dynamic_graph.cpp
  perception/src/graph/static_graph.cpp
)

target_link_libraries(shared_data_sensor
  ${PCL_LIBRARIES}
)

ament_target_dependencies(shared_data_sensor
  ${dependencies}
)

add_library(perception_sensor SHARED
  perception/src/sensor.cpp
)

target_link_libraries(perception_sensor
  shared_data_sensor
)

ament_target_dependencies(perception_sensor
  ${dependencies}
)

add_library(stacked_perception SHARED
  perception/src/stacked_perception.cpp
)

target_link_libraries(stacked_perception
  perception_sensor
)

ament_target_dependencies(stacked_perception
  ${dependencies}
)

add_library(stacked_perception_ros SHARED
  perception/src/perception_3d_ros.cpp
)

target_link_libraries(stacked_perception_ros
  stacked_perception
)

ament_target_dependencies(stacked_perception_ros
  ${dependencies}
)

add_executable(perception_3d_ros_node
  perception/src/perception_3d_node.cpp
)

target_link_libraries(perception_3d_ros_node
  stacked_perception_ros
)

ament_target_dependencies(perception_3d_ros_node
  ${dependencies}
)

add_library(cluster_marking SHARED
  perception/plugins/cluster_marking.cpp
)

target_link_libraries(cluster_marking
  perception_sensor
)

ament_target_dependencies(cluster_marking
  ${dependencies}
)

add_library(cluster_kdtree_marking SHARED
  perception/plugins/cluster_kdtree_marking.cpp
)

target_link_libraries(cluster_kdtree_marking
  perception_sensor
  OpenMP::OpenMP_CXX
)

ament_target_dependencies(cluster_kdtree_marking
  ${dependencies}
)

add_library(depth_camera_buffer SHARED
  perception/plugins/depth_camera/depth_camera_observation.cpp
  perception/plugins/depth_camera/depth_camera_observation_buffer.cpp
  perception/plugins/depth_camera/frustum_utils.cpp
)

target_link_libraries(depth_camera_buffer
  ${PCL_LIBRARIES}
)

ament_target_dependencies(depth_camera_buffer
  ${dependencies}
)

add_library(layers SHARED
  perception/plugins/nothing_layer.cpp
  perception/plugins/no_entry_layer.cpp
  perception/plugins/speed_limit_layer.cpp
  perception/plugins/static_layer.cpp
  perception/plugins/path_blocked_strategy.cpp
  perception/plugins/multilayer_spinning_lidar.cpp
  perception/plugins/depth_camera/depth_camera_layer.cpp
)

target_link_libraries(layers
  cluster_marking 
  cluster_kdtree_marking
  depth_camera_buffer 
  stacked_perception_ros
  OpenMP::OpenMP_CXX
)

ament_target_dependencies(layers
  ${dependencies}
)

set(utils_dependencies
  rclcpp
  sensor_msgs
  builtin_interfaces
  pcl_conversions
  cv_bridge
  image_geometry
  laser_geometry
  tf2_ros
  tf2_sensor_msgs
)

add_executable(depthimg2pointcloud_node perception/utils/depthimg2pointcloud_node.cpp)

target_link_libraries(depthimg2pointcloud_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

ament_target_dependencies(depthimg2pointcloud_node
  ${utils_dependencies}
)

add_executable(laserscan2pointcloud_node perception/utils/laserscan2pointcloud_node.cpp)

target_link_libraries(laserscan2pointcloud_node
  ${PCL_LIBRARIES}
)

ament_target_dependencies(laserscan2pointcloud_node
  ${utils_dependencies}
)

add_library(a_star_on_graph SHARED
  src/a_star_on_pc.cpp
  src/a_star_on_pre_graph.cpp
)

target_link_libraries(a_star_on_graph
  ${PCL_LIBRARIES}
)

ament_target_dependencies(a_star_on_graph
  ${dependencies}
)

add_library(global_planner SHARED
  src/global_planner.cpp
)

target_link_libraries(global_planner
  a_star_on_graph
)

ament_target_dependencies(global_planner
  ${dependencies}
)

add_library(dynamic_window_aware_global_planner SHARED
  src/dynamic_window_aware_global_planner.cpp
)

target_link_libraries(dynamic_window_aware_global_planner
  global_planner
)

ament_target_dependencies(dynamic_window_aware_global_planner
  ${dependencies}
)

add_executable(global_planner_node
  src/global_planner_node.cpp
)

target_link_libraries(global_planner_node 
  dynamic_window_aware_global_planner
)

ament_target_dependencies(global_planner_node
  ${dependencies}
)

add_executable(occupancy2ground
  utils/occupancy2ground.cpp
)

target_link_libraries(occupancy2ground 
  ${PCL_LIBRARIES}
  yaml-cpp
  OpenMP::OpenMP_CXX
)

ament_target_dependencies(occupancy2ground
  ${dependencies}
)

add_executable(dummy_pc_publisher
  test/dummy_pc_pub.cpp
)

target_link_libraries(dummy_pc_publisher 
  ${PCL_LIBRARIES}
)

ament_target_dependencies(dummy_pc_publisher
  ${dependencies}
)

target_link_libraries(a_star_on_graph stacked_perception_ros)
target_link_libraries(shared_data_sensor "${cpp_typesupport_target}")
target_link_libraries(perception_sensor "${cpp_typesupport_target}")
target_link_libraries(stacked_perception "${cpp_typesupport_target}")
target_link_libraries(stacked_perception_ros "${cpp_typesupport_target}")
target_link_libraries(cluster_marking "${cpp_typesupport_target}")
target_link_libraries(cluster_kdtree_marking "${cpp_typesupport_target}")
target_link_libraries(depth_camera_buffer "${cpp_typesupport_target}")
target_link_libraries(layers "${cpp_typesupport_target}")
target_link_libraries(a_star_on_graph "${cpp_typesupport_target}")
target_link_libraries(global_planner "${cpp_typesupport_target}")
target_link_libraries(dynamic_window_aware_global_planner "${cpp_typesupport_target}")
target_link_libraries(perception_3d_ros_node "${cpp_typesupport_target}")
target_link_libraries(depthimg2pointcloud_node "${cpp_typesupport_target}")
target_link_libraries(laserscan2pointcloud_node "${cpp_typesupport_target}")
target_link_libraries(global_planner_node "${cpp_typesupport_target}")
target_link_libraries(occupancy2ground "${cpp_typesupport_target}")
target_link_libraries(dummy_pc_publisher "${cpp_typesupport_target}")

# Export code libraries together with the rosidl interface targets.
foreach(library IN ITEMS shared_data_sensor perception_sensor stacked_perception stacked_perception_ros cluster_marking cluster_kdtree_marking depth_camera_buffer layers a_star_on_graph global_planner dynamic_window_aware_global_planner)
  target_include_directories(${library} PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/perception/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/small_gicp/include>"
    "$<INSTALL_INTERFACE:include>"
  )
endforeach()

install(TARGETS
  shared_data_sensor
  perception_sensor
  stacked_perception
  stacked_perception_ros
  cluster_marking
  cluster_kdtree_marking
  depth_camera_buffer
  layers
  a_star_on_graph
  global_planner
  dynamic_window_aware_global_planner
  EXPORT dddmr_global_planner_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
install(TARGETS
  perception_3d_ros_node
  depthimg2pointcloud_node
  laserscan2pointcloud_node
  global_planner_node
  occupancy2ground
  dummy_pc_publisher
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ perception/include/ third_party/small_gicp/include/ DESTINATION include)
install(FILES third_party/small_gicp/LICENSE DESTINATION share/${PROJECT_NAME}/licenses RENAME small_gicp.LICENSE)
install(DIRECTORY launch config rviz data DESTINATION share/${PROJECT_NAME})
install(DIRECTORY perception/launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY perception/config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY perception/rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
install(DIRECTORY perception/map/ DESTINATION share/${PROJECT_NAME}/map)
install(PROGRAMS script/example_client.py script/dwa_global_planner_client.py DESTINATION lib/${PROJECT_NAME})
pluginlib_export_plugin_description_file(dddmr_global_planner perception/perception_3d_plugins.xml)

ament_export_include_directories(include)
ament_export_targets(dddmr_global_planner_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} rosidl_default_runtime PCL OpenCV OpenMP)
ament_package()
