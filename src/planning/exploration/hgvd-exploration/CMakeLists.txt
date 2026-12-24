cmake_minimum_required(VERSION 3.16)
project(hgvd_exploration)
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
foreach(dependency lifecycle_msgs rclcpp rclcpp_action geometry_msgs nav_msgs nav2_msgs tf2 tf2_ros visualization_msgs)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(hgvd_core STATIC src/planner.cpp src/spatial_index.cpp)
target_compile_features(hgvd_core PUBLIC cxx_std_17)
target_include_directories(hgvd_core PUBLIC include PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(hgvd_core PRIVATE ${OpenCV_LIBS})
add_executable(hgvd_explorer src/explorer.cpp)
target_link_libraries(hgvd_explorer hgvd_core)
ament_target_dependencies(hgvd_explorer lifecycle_msgs rclcpp rclcpp_action geometry_msgs nav_msgs nav2_msgs
  tf2 tf2_ros visualization_msgs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hgvd_core PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(hgvd_explorer PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS hgvd_explorer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(explorer_return_home_test
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/explorer_return_home_test.py"
    TIMEOUT 30 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  ament_add_test(explorer_arrival_test
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/explorer_arrival_test.py"
    TIMEOUT 30 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  ament_add_test(explorer_goal_hold_test
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/explorer_goal_hold_test.py"
    TIMEOUT 40 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  foreach(recovery_case backup fallback occupied exhausted turn_retreat no_gain blocked_turn)
    ament_add_test(explorer_recovery_${recovery_case}
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/explorer_clearance_recovery_test.py" "${recovery_case}"
      TIMEOUT 25 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endforeach()
  ament_add_gtest(hgvd_core_test test/planner_test.cpp)
  target_link_libraries(hgvd_core_test hgvd_core)
endif()
ament_package()
