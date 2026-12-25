"""Cartographer 2D for the MID360 single-process case, consuming a 2D PointCloud2.

Inputs:
  points2 (remapped to /cloud_2d)  sensor_msgs/PointCloud2 with z=0  <- 2D compressed MID360 cloud
  imu     (remapped to /livox/imu) sensor_msgs/Imu

No FAST-LIO / no external odom. The Lua config cartographer_mid360_single.lua sets
num_point_clouds=1, num_laser_scans=0, provide_odom_frame=true; Cartographer publishes
map->odom->base_footprint itself. tf_to_odom.py bridges that TF to /odom.
Separate from the legacy nav2_planner_bringup/cartographer_simple_launch.py (/scan).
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
            '-configuration_basename', 'cartographer_mid360_single.lua',
        ],
        remappings=[
            ('points2', '/cloud_2d'),
            ('imu', '/livox/imu'),
        ],
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    # Cartographer publishes only odom->base_footprint TF, not nav_msgs/Odometry.
    tf_to_odom_node = Node(
        package='nav2_planner_bringup',
        executable='tf_to_odom.py',
        name='tf_to_odometry',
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
        tf_to_odom_node,
        rviz_node,
    ])
