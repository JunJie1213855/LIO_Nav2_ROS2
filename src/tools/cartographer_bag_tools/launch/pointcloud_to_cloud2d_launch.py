"""Start the MID360 3D PointCloud2 -> compressed 2D PointCloud2 (z=0) adapter."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        ('input_topic', '/livox/lidar'),
        ('output_topic', '/cloud_2d'),
        ('input_frame', 'livox_frame'),
        ('min_height', '0.3'),
        ('max_height', '2.0'),
        ('range_min', '0.05'),
        ('range_max', '40.0'),
        ('use_sim_time', 'true'),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in args],
        Node(
            package='cartographer_bag_tools',
            executable='pointcloud_to_cloud2d_node',
            name='pointcloud_to_cloud2d',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'input_topic': LaunchConfiguration('input_topic'),
                'output_topic': LaunchConfiguration('output_topic'),
                'input_frame': LaunchConfiguration('input_frame'),
                'min_height': ParameterValue(LaunchConfiguration('min_height'), value_type=float),
                'max_height': ParameterValue(LaunchConfiguration('max_height'), value_type=float),
                'range_min': ParameterValue(LaunchConfiguration('range_min'), value_type=float),
                'range_max': ParameterValue(LaunchConfiguration('range_max'), value_type=float),
            }],
        ),
    ])
