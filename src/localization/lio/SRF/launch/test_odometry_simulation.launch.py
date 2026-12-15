"""Replay an existing ROS 2 bag containing LaserScan and the laser extrinsic TF."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    odometry_launch = Path(get_package_share_directory('srf_laser_odometry')) / 'launch' / 'srf_laser_odometry.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('bag_path', description='Path to a ROS 2 bag directory'),
        DeclareLaunchArgument('laser_scan_topic', default_value='/scan'),
        DeclareLaunchArgument('base_frame_id', default_value='base_link'),
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(odometry_launch)), launch_arguments={
            'use_sim_time': 'true',
            'laser_scan_topic': LaunchConfiguration('laser_scan_topic'),
            'base_frame_id': LaunchConfiguration('base_frame_id'),
            'odom_frame_id': LaunchConfiguration('odom_frame_id'),
            'publish_tf': LaunchConfiguration('publish_tf'),
        }.items()),
        ExecuteProcess(cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag_path'), '--clock'], output='screen'),
    ])
