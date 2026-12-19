"""TARE exploration and /way_point -> SCAN goal bridge only.

Requires the existing LIO + sensor_scan_generation pipeline. This launch owns
world->odom. Start SCAN and its controller separately in the scan_planner package.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    tare = get_package_share_directory('tare_planner')
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('goal_height', default_value='0.25',
                             description='Bridge output Z; match SCAN manual-target height'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='world_to_odom_tf', parameters=[sim],
             arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom']),
        Node(package='tare_planner', executable='tare_planner_node',
             name='tare_planner_node', output='screen',
             parameters=[os.path.join(tare, 'gazebo_indoor.yaml'), sim]),
        Node(package='tare_planner', executable='tare_scan_goal_bridge.py',
             name='tare_scan_goal_bridge', output='screen', parameters=[sim, {
                 'goal_height': ParameterValue(LaunchConfiguration('goal_height'), value_type=float),
             }],
             remappings=[('scan_goal', '/tare_scan/goal')]),
    ])
