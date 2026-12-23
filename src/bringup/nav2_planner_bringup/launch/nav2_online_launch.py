"""Nav2 在线建图导航启动入口。

支持 slam_toolbox 或 Cartographer 提供 /map 和 map→odom TF。
依赖 /scan、/odom 与完整 map→odom→base_footprint→laser TF 链。
此文件直接创建 Nav2 规划、控制、行为树和恢复行为服务器，
并由生命周期管理器激活；不启动 SLAM、AMCL 或 map_server。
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
        'velocity_smoother',
        'planner_server',
        'controller_server',
        'bt_navigator',
        'behavior_server',
    ]

    # ================ 全局路径规划：nav2_planner / planner_server ================
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # ================ 局部控制：nav2_controller / controller_server（输出 /cmd_vel_nav，交给速度平滑器）================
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
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        )]

    # ================ 导航行为树：nav2_bt_navigator / bt_navigator ================
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # ================ 恢复行为：nav2_behaviors / behavior_server ================
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    # ================ 速度平滑：控制/恢复指令 -> 限加速度 -> Gazebo /cmd_vel ================
    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav'),
                    ('cmd_vel_smoothed', 'cmd_vel')],
    )

    # ================ 生命周期管理：按顺序配置、激活上述 Nav2 节点 ================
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
        velocity_smoother,
        lifecycle_manager,
    ])
