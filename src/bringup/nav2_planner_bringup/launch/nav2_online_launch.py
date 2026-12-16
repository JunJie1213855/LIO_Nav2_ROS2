"""Nav2 在线 SLAM 导航启动文件（配合 Cartographer 2D SLAM）

不启动 map_server / AMCL —— 全局代价地图的 static_layer 直接订阅
Cartographer occupancy_grid_node 发布的 /map 话题。

依赖: /map (Cartographer), /scan, /odom, map→odom TF (Cartographer)

用法:
  ros2 launch nav2_planner_bringup nav2_online_launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    me_share_path = get_package_share_directory('nav2_planner_bringup')
    params_file = LaunchConfiguration('params_file')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    autostart = LaunchConfiguration('autostart', default='true')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true')
    declare_autostart = DeclareLaunchArgument(
        'autostart', default_value='true')

    lifecycle_nodes = [
        'planner_server',
        'controller_server',
        'bt_navigator',
        'behavior_server',
    ]

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    def launch_controller(context):
        overrides = {'use_sim_time': use_sim_time}
        tolerance = LaunchConfiguration('goal_xy_tolerance').perform(context)
        if tolerance:
            tolerance = float(tolerance)
            overrides.update({
                'FollowPath.xy_goal_tolerance': tolerance,
                'general_goal_checker.xy_goal_tolerance': tolerance,
            })
        return [Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, overrides],
        )]

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': autostart},
            {'node_names': lifecycle_nodes},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            me_share_path, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('goal_xy_tolerance', default_value='',
                              description='Shared DWB rotation and goal checker XY tolerance in meters'),
        declare_use_sim_time,
        declare_autostart,
        planner_server,
        OpaqueFunction(function=launch_controller),
        bt_navigator,
        behavior_server,
        lifecycle_manager,
    ])
