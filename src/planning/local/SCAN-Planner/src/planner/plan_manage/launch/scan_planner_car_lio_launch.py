"""SCAN local planning and differential-drive control using registered LIO data.

Consumes PoseStamped goals; does not start TARE, the waypoint bridge, or TF.
The TARE launch supplies world->odom for existing visualization markers.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('scan_planner'), 'config')
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('goal_topic', default_value='/tare_scan/goal'),
        DeclareLaunchArgument('body_pose_topic', default_value='/odom'),
        DeclareLaunchArgument('sensor_pose_topic', default_value='/odom'),
        DeclareLaunchArgument('cloud_topic', default_value='/registered_scan'),
        Node(package='scan_planner', executable='scan_planner_node',
             name='scan_planner_node', output='screen',
             parameters=[os.path.join(config, 'planner.yaml'),
                         os.path.join(config, 'car_lio.yaml'), sim],
             remappings=[('body_pose', LaunchConfiguration('body_pose_topic')),
                         ('sensor_pose', LaunchConfiguration('sensor_pose_topic')),
                         ('cloud', LaunchConfiguration('cloud_topic')),
                         ('move_base_simple/goal', LaunchConfiguration('goal_topic'))]),
        Node(package='scan_planner', executable='closed_loop_controller_car',
             name='closed_loop_controller_car', output='screen',
             parameters=[os.path.join(config, 'controllers.yaml'),
                         os.path.join(config, 'car_lio.yaml'), sim],
             remappings=[('body_pose', LaunchConfiguration('body_pose_topic')),
                         ('cmd_vel', '/cmd_vel')]),
    ])
