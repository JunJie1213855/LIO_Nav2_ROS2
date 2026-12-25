cmake_minimum_required(VERSION 3.8)
project(cartographer_bag_tools)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/multi_echo_to_laser_scan.py
        DESTINATION lib/${PROJECT_NAME} RENAME multi_echo_to_laser_scan)
install(PROGRAMS scripts/occupancy_grid_threshold.py
        DESTINATION lib/${PROJECT_NAME} RENAME occupancy_grid_threshold_node)
install(PROGRAMS scripts/pointcloud_to_cloud2d.py
        DESTINATION lib/${PROJECT_NAME} RENAME pointcloud_to_cloud2d_node)
install(DIRECTORY launch rviz config DESTINATION share/${PROJECT_NAME})
ament_package()
