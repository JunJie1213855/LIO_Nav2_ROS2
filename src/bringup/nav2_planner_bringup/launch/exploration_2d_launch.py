"""Gazebo + laser odometry + online SLAM + Nav2 + autonomous HGVD exploration."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('nav2_planner_bringup')
    sim = get_package_share_directory('get_urdf')
    hgvd = get_package_share_directory('hgvd_exploration')

    def include(path, arguments):
        return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                                     launch_arguments=arguments.items())])

    return LaunchDescription([
        DeclareLaunchArgument('estimator', default_value='srf', choices=['srf', 'rf2o']),
        DeclareLaunchArgument('world_path', default_value=os.path.join(
            sim, 'worlds', 'test_world_2d_stable.world')),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('navigation_enabled', default_value='true'),
        DeclareLaunchArgument('return_to_start', default_value='false'),
        include(os.path.join(bringup, 'launch', 'mapping_2d_launch.py'), {
            'estimator': LaunchConfiguration('estimator'),
            'world_path': LaunchConfiguration('world_path'),
            'gazebo_gui': LaunchConfiguration('gazebo_gui'),
            'rviz': 'false', 'teleop': 'false',
        }),
        include(os.path.join(bringup, 'launch', 'nav2_online_launch.py'), {
            'use_sim_time': 'true', 'autostart': 'true',
            'params_file': os.path.join(bringup, 'config', 'nav2_2d_exploration_params.yaml'),
        }),
        include(os.path.join(hgvd, 'launch', 'explore.launch.py'), {
            'use_sim_time': 'true', 'robot_base_frame': 'base_footprint',
            'rviz': 'false', 'visualize': 'true',
            'navigation_enabled': LaunchConfiguration('navigation_enabled'),
            'return_to_start': LaunchConfiguration('return_to_start'),
        }),
        Node(package='rviz2', executable='rviz2', name='rviz2_exploration_2d',
             arguments=['-d', os.path.join(bringup, 'rviz', 'exploration_2d.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
