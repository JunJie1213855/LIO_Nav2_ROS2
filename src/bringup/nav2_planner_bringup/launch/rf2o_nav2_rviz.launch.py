import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(
            get_package_share_directory('nav2_planner_bringup'), 'rviz', 'nav2_rf2o.rviz')),
        DeclareLaunchArgument('rviz_name', default_value='rviz2_rf2o_nav2'),
        # ================ RViz 节点：加载二维建图导航视图和 Nav2 Goal 工具 ================
        Node(package='rviz2', executable='rviz2', name=LaunchConfiguration('rviz_name'),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
