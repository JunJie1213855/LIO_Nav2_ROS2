cmake_minimum_required(VERSION 3.14)
project(srf_laser_odometry)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(mrpt-poses REQUIRED)
find_package(mrpt-system REQUIRED)

add_executable(srf_laser_odometry_node
  src/srf_node.cpp src/laser_odometry_refscans.cpp)
ament_target_dependencies(srf_laser_odometry_node
  rclcpp nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(srf_laser_odometry_node Eigen3::Eigen mrpt::poses mrpt::system)

add_executable(srf_to_txt_node src/srf_to_txt_node.cpp)
ament_target_dependencies(srf_to_txt_node rclcpp nav_msgs tf2 tf2_geometry_msgs)

install(TARGETS srf_laser_odometry_node srf_to_txt_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ros2_smoke test/test_ros2_smoke.py TIMEOUT 120)
endif()
ament_package()
