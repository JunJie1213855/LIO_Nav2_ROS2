import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("relocalization"), "config", "relocalization_robo.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_config,
            description="Relocalization ROS parameter YAML",
        ),
        Node(
            package="relocalization",
            executable="global_relocalization_node",
            output="screen",
            emulate_tty=True,
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
            parameters=[
                ParameterFile(LaunchConfiguration("params_file"), allow_substs=True)
            ],
        ),
    ])
