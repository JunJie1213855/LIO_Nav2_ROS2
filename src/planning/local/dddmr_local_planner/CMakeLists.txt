cmake_minimum_required(VERSION 3.16)
project(dddmr_local_planner)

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
find_package(ackermann_msgs REQUIRED)
find_package(dddmr_global_planner REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenMP REQUIRED)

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
  ackermann_msgs
  dddmr_global_planner
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PToPMoveBase.action"
  "action/RecoveryBehaviors.action"
  "action/TagDocking.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs action_msgs nav_msgs sensor_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(include base_trajectory/include trajectory_generators/include mpc_critics/include local_planner/include recovery_behaviors/include ${PCL_INCLUDE_DIRS} ${OpenMP_CXX_INCLUDE_DIRS})

add_library(dddmr_states SHARED src/core/dddmr_enum_states.cpp)
ament_target_dependencies(dddmr_states ${dependencies})
target_link_libraries(dddmr_states "${cpp_typesupport_target}")

add_library(base_trajectory SHARED
  base_trajectory/src/trajectory.cpp
)

target_link_libraries(base_trajectory
  ${PCL_LIBRARIES}
)

ament_target_dependencies(base_trajectory
  ${dependencies}
)

add_library(trajectory_generator_theory SHARED
  trajectory_generators/src/trajectory_generator_theory.cpp
)

target_link_libraries(trajectory_generator_theory
  ${PCL_LIBRARIES}
  OpenMP::OpenMP_CXX
)

ament_target_dependencies(trajectory_generator_theory
  ${dependencies}
)

add_library(stacked_generator SHARED
  trajectory_generators/src/stacked_generator.cpp
)

target_link_libraries(stacked_generator
  trajectory_generator_theory
)

ament_target_dependencies(stacked_generator
  ${dependencies}
)

add_library(trajectory_generator_ros SHARED
  trajectory_generators/src/trajectory_generators_ros.cpp
)

target_link_libraries(trajectory_generator_ros
  stacked_generator
)

ament_target_dependencies(trajectory_generator_ros
  ${dependencies}
)

add_library(theories SHARED
  trajectory_generators/theories/dd_rotate_inplace_theory.cpp
  trajectory_generators/theories/ak_simple_trajectory_generator_theory.cpp
  trajectory_generators/theories/ak_rotate_in_place_theory.cpp
  trajectory_generators/theories/ak_rotate_reeds_shepp_theory.cpp
  trajectory_generators/theories/dd_simple_trajectory_generator_theory.cpp
  trajectory_generators/theories/omni_simple_trajectory_generator_theory.cpp
  trajectory_generators/theories/one_state_trajectory_generator_theory.cpp
)

target_link_libraries(theories
  trajectory_generator_ros
)

ament_target_dependencies(theories
  ${dependencies}
)

add_executable(trajectory_generators_node
  trajectory_generators/src/trajectory_generators_node.cpp
)

target_link_libraries(trajectory_generators_node 
  trajectory_generator_ros
  theories
)

ament_target_dependencies(trajectory_generators_node
  ${dependencies}
)

add_library(scoring_model SHARED
  mpc_critics/src/scoring_model.cpp
)

target_link_libraries(scoring_model
  ${PCL_LIBRARIES}
)

ament_target_dependencies(scoring_model
  ${dependencies}
)

add_library(stacked_scoring_model SHARED
  mpc_critics/src/stacked_scoring_model.cpp
)

target_link_libraries(stacked_scoring_model
  scoring_model
)

ament_target_dependencies(stacked_scoring_model
  ${dependencies}
)

add_library(mpc_critics_ros SHARED
  mpc_critics/src/mpc_critics_ros.cpp
)

target_link_libraries(mpc_critics_ros
  stacked_scoring_model
)

ament_target_dependencies(mpc_critics_ros
  ${dependencies}
)

add_library(critics SHARED
  mpc_critics/models/pure_pursuit_model.cpp
  mpc_critics/models/collision_model.cpp
  mpc_critics/models/collision_min_max_model.cpp
  mpc_critics/models/shortest_angle_model.cpp
  mpc_critics/models/stick_path_model.cpp
  mpc_critics/models/target_ranging_model.cpp
  mpc_critics/models/toward_global_plan_model.cpp
  mpc_critics/models/twirling_model.cpp
)

target_link_libraries(critics
  mpc_critics_ros
)

ament_target_dependencies(critics
  ${dependencies}
)

add_executable(mpc_critics_node
  mpc_critics/src/mpc_critics_node.cpp
)

target_link_libraries(mpc_critics_node
  mpc_critics_ros
)

ament_target_dependencies(mpc_critics_node
  ${dependencies}
)

add_library(local_planner SHARED
  local_planner/src/local_planner.cpp
)

target_link_libraries(local_planner
  ${PCL_LIBRARIES}
)

ament_target_dependencies(local_planner
  ${dependencies}
)

add_executable(local_planner_node
  local_planner/src/local_planner_node.cpp
)

target_link_libraries(local_planner_node 
  local_planner
)

ament_target_dependencies(local_planner_node
  ${dependencies}
)

add_executable(local_planner_play_ground_node
  local_planner/src/local_planner_play_ground_node.cpp
)

target_link_libraries(local_planner_play_ground_node 
  local_planner
)

ament_target_dependencies(local_planner_play_ground_node
  ${dependencies}
)

add_executable(ackermann_play_ground_node
  local_planner/src/ackermann_play_ground_node.cpp
)

add_executable(ackermann_drive_to_cmd_vel_node
  local_planner/src/ackermann_drive_to_cmd_vel_node.cpp
)

ament_target_dependencies(ackermann_drive_to_cmd_vel_node
  rclcpp
  geometry_msgs
  ackermann_msgs
  visualization_msgs
  tf2
  tf2_geometry_msgs
)

target_link_libraries(ackermann_play_ground_node 
  local_planner
)

ament_target_dependencies(ackermann_play_ground_node
  ${dependencies}
)

add_library(robot_behavior SHARED
  recovery_behaviors/src/robot_behavior.cpp
)

target_link_libraries(robot_behavior
  ${PCL_LIBRARIES}
)

ament_target_dependencies(robot_behavior
  ${dependencies}
)

add_library(stacked_robot_behavior SHARED
  recovery_behaviors/src/stacked_robot_behavior.cpp
)

target_link_libraries(stacked_robot_behavior
  robot_behavior
)

ament_target_dependencies(stacked_robot_behavior
  ${dependencies}
)

add_library(recovery_behaviors_ros SHARED
  recovery_behaviors/src/recovery_behaviors_ros.cpp
)

target_link_libraries(recovery_behaviors_ros
  stacked_robot_behavior
)

ament_target_dependencies(recovery_behaviors_ros
  ${dependencies}
)

add_library(behaviors SHARED
  recovery_behaviors/behaviors/rotate_inplace_behavior.cpp
  recovery_behaviors/behaviors/position_control_behavior.cpp
)

target_link_libraries(behaviors
  recovery_behaviors_ros
)

ament_target_dependencies(behaviors
  ${dependencies}
)

add_executable(recovery_behaviors_node
  recovery_behaviors/src/recovery_behaviors_node.cpp
)

target_link_libraries(recovery_behaviors_node 
  recovery_behaviors_ros
)

ament_target_dependencies(recovery_behaviors_node
  ${dependencies}
)
target_link_libraries(base_trajectory dddmr_states "${cpp_typesupport_target}")
target_link_libraries(trajectory_generator_theory dddmr_states "${cpp_typesupport_target}")
target_link_libraries(trajectory_generator_theory base_trajectory)
target_link_libraries(stacked_generator dddmr_states "${cpp_typesupport_target}")
target_link_libraries(stacked_generator base_trajectory)
target_link_libraries(trajectory_generator_ros dddmr_states "${cpp_typesupport_target}")
target_link_libraries(trajectory_generator_ros base_trajectory)
target_link_libraries(theories dddmr_states "${cpp_typesupport_target}")
target_link_libraries(theories base_trajectory)
target_link_libraries(scoring_model dddmr_states "${cpp_typesupport_target}")
target_link_libraries(scoring_model base_trajectory)
target_link_libraries(stacked_scoring_model dddmr_states "${cpp_typesupport_target}")
target_link_libraries(stacked_scoring_model base_trajectory)
target_link_libraries(mpc_critics_ros dddmr_states "${cpp_typesupport_target}")
target_link_libraries(mpc_critics_ros base_trajectory)
target_link_libraries(critics dddmr_states "${cpp_typesupport_target}")
target_link_libraries(critics base_trajectory)
target_link_libraries(local_planner dddmr_states "${cpp_typesupport_target}")
target_link_libraries(local_planner base_trajectory)
target_link_libraries(robot_behavior dddmr_states "${cpp_typesupport_target}")
target_link_libraries(robot_behavior base_trajectory)
target_link_libraries(stacked_robot_behavior dddmr_states "${cpp_typesupport_target}")
target_link_libraries(stacked_robot_behavior base_trajectory)
target_link_libraries(recovery_behaviors_ros dddmr_states "${cpp_typesupport_target}")
target_link_libraries(recovery_behaviors_ros base_trajectory)
target_link_libraries(behaviors dddmr_states "${cpp_typesupport_target}")
target_link_libraries(behaviors base_trajectory)
target_link_libraries(trajectory_generators_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(trajectory_generators_node base_trajectory)
target_link_libraries(mpc_critics_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(mpc_critics_node base_trajectory)
target_link_libraries(local_planner_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(local_planner_node base_trajectory)
target_link_libraries(local_planner_play_ground_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(local_planner_play_ground_node base_trajectory)
target_link_libraries(ackermann_play_ground_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(ackermann_play_ground_node base_trajectory)
target_link_libraries(ackermann_drive_to_cmd_vel_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(ackermann_drive_to_cmd_vel_node base_trajectory)
target_link_libraries(recovery_behaviors_node dddmr_states "${cpp_typesupport_target}")
target_link_libraries(recovery_behaviors_node base_trajectory)
target_link_libraries(local_planner trajectory_generator_ros mpc_critics_ros)
target_link_libraries(recovery_behaviors_ros trajectory_generator_ros mpc_critics_ros)

# Export code libraries together with the rosidl interface targets.
foreach(library IN ITEMS dddmr_states base_trajectory trajectory_generator_theory stacked_generator trajectory_generator_ros theories scoring_model stacked_scoring_model mpc_critics_ros critics local_planner robot_behavior stacked_robot_behavior recovery_behaviors_ros behaviors)
  target_include_directories(${library} PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/base_trajectory/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/trajectory_generators/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/mpc_critics/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/local_planner/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/recovery_behaviors/include>"
    "$<INSTALL_INTERFACE:include>"
  )
endforeach()

install(TARGETS
  dddmr_states
  base_trajectory
  trajectory_generator_theory
  stacked_generator
  trajectory_generator_ros
  theories
  scoring_model
  stacked_scoring_model
  mpc_critics_ros
  critics
  local_planner
  robot_behavior
  stacked_robot_behavior
  recovery_behaviors_ros
  behaviors
  EXPORT dddmr_local_planner_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
install(TARGETS
  trajectory_generators_node
  mpc_critics_node
  local_planner_node
  local_planner_play_ground_node
  ackermann_play_ground_node
  ackermann_drive_to_cmd_vel_node
  recovery_behaviors_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY base_trajectory/include/ DESTINATION include)
install(DIRECTORY trajectory_generators/include/ DESTINATION include)
install(DIRECTORY trajectory_generators/launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY trajectory_generators/config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY mpc_critics/include/ DESTINATION include)
install(DIRECTORY mpc_critics/launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY mpc_critics/config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY local_planner/include/ DESTINATION include)
install(DIRECTORY local_planner/launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY local_planner/config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY local_planner/rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
install(DIRECTORY recovery_behaviors/include/ DESTINATION include)
install(DIRECTORY recovery_behaviors/launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY recovery_behaviors/config/ DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS recovery_behaviors/script/example_client.py DESTINATION lib/${PROJECT_NAME} RENAME recovery_example_client.py)
pluginlib_export_plugin_description_file(dddmr_local_planner trajectory_generators/trajectory_generators.xml)
pluginlib_export_plugin_description_file(dddmr_local_planner mpc_critics/mpc_critics.xml)
pluginlib_export_plugin_description_file(dddmr_local_planner recovery_behaviors/recovery_behaviors.xml)

ament_export_include_directories(include)
ament_export_targets(dddmr_local_planner_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} rosidl_default_runtime PCL OpenMP)
ament_package()
