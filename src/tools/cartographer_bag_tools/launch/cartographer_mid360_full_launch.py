"""Cartographer 2D for MID360 + FAST-LIO full pipeline, consuming a 2D PointCloud2.

Inputs:
  points2 (remapped to /cloud_2d)  sensor_msgs/PointCloud2 with z=0  <- 2D compressed MID360 cloud
  imu     (remapped to /livox/imu) sensor_msgs/Imu
  odom    (remapped to /odom)      nav_msgs/Odometry + TF odom->base_footprint from sensor_scan_generation

The Lua config cartographer_mid360_full.lua sets num_point_clouds=1 and
num_laser_scans=0. It is deliberately separate from the legacy
nav2_planner_bringup/cartographer_mapping.launch.py (which consumes /scan LaserScan)
so other workflows are not changed.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    tools_share = get_package_share_directory('cartographer_bag_tools')
    config_dir = os.path.join(tools_share, 'config')
    rviz_config = os.path.join(get_package_share_directory('nav2_planner_bringup'),
                               'rviz', 'cartographer_mapping.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz')

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        arguments=[
            '-configuration_directory', config_dir,
            '-configuration_basename', 'cartographer_mid360_full.lua',
        ],
        remappings=[
            # Must match num_point_clouds=1: Cartographer's PointCloud2 topic is points2.
            ('points2', '/cloud_2d'),
            ('imu', '/livox/imu'),
            ('odom', '/odom'),
        ],
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        cartographer_node,
        occupancy_grid_node,
        rviz_node,
    ])
