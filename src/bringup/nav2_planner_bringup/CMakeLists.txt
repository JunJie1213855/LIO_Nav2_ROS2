cmake_minimum_required(VERSION 3.8)
project(nav2_planner_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

install(DIRECTORY
  launch
  config
  map
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY pcd
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(PROGRAMS
  scripts/send_goal.py
  scripts/cloud_z_filter.py
  scripts/cloud_frame_transform.py
  scripts/tf_to_odom.py
  scripts/waypoint_follower.py
  scripts/terrain_cloud_generator.py
  scripts/far_local_planner.py
  DESTINATION lib/${PROJECT_NAME}
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(rf2o_collision_contract
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/rf2o_collision_contract.py"
    TIMEOUT 20 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
