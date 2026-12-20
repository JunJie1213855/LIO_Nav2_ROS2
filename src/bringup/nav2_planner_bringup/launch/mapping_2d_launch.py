"""Gazebo Classic + RF2O/SRF + slam_toolbox; no Nav2 or competing TF publishers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    estimator = LaunchConfiguration('estimator').perform(context)
    if estimator not in ('rf2o', 'srf'):
        raise RuntimeError('estimator must be rf2o or srf')
    sim = get_package_share_directory('get_urdf')
    bringup = get_package_share_directory('nav2_planner_bringup')
    package = estimator + '_laser_odometry'
    odom_arguments = {
        'laser_scan_topic': '/scan_raw',
        'odom_topic': '/odom',
        'base_frame_id': 'base_footprint',
        'odom_frame_id': 'odom',
        'publish_tf': 'true',
        'use_sim_time': 'true',
    }
    odom_arguments.update({'freq': '10.0'} if estimator == 'rf2o'
                          else {'operation_mode': 'HYBRID'})
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'get_urdf_launch.py')),
            launch_arguments={
                'robot': 'diff_robot_2d_laser_odom',
                'world_path': LaunchConfiguration('world_path'),
                'rviz': 'false',
                'gui': LaunchConfiguration('gazebo_gui'),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory(package), 'launch', package + '.launch.py')),
            launch_arguments=odom_arguments.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'slam_params_file': os.path.join(bringup, 'config', 'slam_toolbox_2d_params.yaml'),
            }.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('scan_tf_gate'), 'launch', 'scan_tf_gate.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        Node(package='gui_teleop', executable='gui_teleop_node',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('teleop')), output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2_mapping_2d',
             arguments=['-d', os.path.join(bringup, 'rviz', 'mapping_2d.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]


def generate_launch_description():
    sim = get_package_share_directory('get_urdf')
    return LaunchDescription([
        DeclareLaunchArgument('estimator', default_value='srf',
                              description='Laser odometry: srf or rf2o'),
        DeclareLaunchArgument('world_path', default_value=os.path.join(
            sim, 'worlds', 'test_world_2d_stable.world')),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
