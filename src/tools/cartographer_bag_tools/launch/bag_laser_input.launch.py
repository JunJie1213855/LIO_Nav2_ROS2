"""Bag-only sensor input: MultiEchoLaserScan -> LaserScan, plus base->laser TF.

The dataset is recorded by a backpack carrying the horizontal SICK scanner at
the origin of horizontal_laser_link.  Treat that link as the robot base
projection (x=y=0) for RF2O; the 0.26 m z offset mirrors the simulation's
base_footprint->base_link->laser mounting and does not alter planar motion.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = [
        ('use_sim_time', 'true'),
        ('input_topic', '/horizontal_laser_2d'),
        ('output_topic', '/scan_raw'),
        ('echo_index', '0'),
        ('drop_at_range_max', 'true'),
        ('base_frame', 'base_footprint'),
        ('laser_frame', 'horizontal_laser_link'),
        ('laser_x', '0.0'),
        ('laser_y', '0.0'),
        ('laser_z', '0.26'),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults],
        Node(
            package='cartographer_bag_tools',
            executable='multi_echo_to_laser_scan',
            name='multi_echo_to_laser_scan',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'input_topic': LaunchConfiguration('input_topic'),
                'output_topic': LaunchConfiguration('output_topic'),
                'echo_index': ParameterValue(
                    LaunchConfiguration('echo_index'), value_type=int),
                'drop_at_range_max': ParameterValue(
                    LaunchConfiguration('drop_at_range_max'), value_type=bool),
            }],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='bag_base_to_laser_tf',
            output='screen',
            arguments=[
                '--x', LaunchConfiguration('laser_x'),
                '--y', LaunchConfiguration('laser_y'),
                '--z', LaunchConfiguration('laser_z'),
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', LaunchConfiguration('laser_frame'),
            ],
        ),
    ])
