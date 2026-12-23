"""已有地图导航：RF2O 里程计 + map_server / AMCL 重定位 + Nav2。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory('nav2_planner_bringup')
    sim = get_package_share_directory('get_urdf')

    def include(filename, arguments, package='nav2_planner_bringup', condition=None):
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(package), 'launch', filename)),
            launch_arguments=arguments.items(), **({'condition': condition} if condition else {}))])

    def validate_world(context):
        path = LaunchConfiguration('world_path').perform(context)
        if not os.path.isfile(path):
            raise RuntimeError(f'World file does not exist: {path}')
        map_path = LaunchConfiguration('map').perform(context)
        if not os.path.isfile(map_path):
            raise RuntimeError(f'Map YAML does not exist: {map_path}')
        return []

    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', EnvironmentVariable(
            'RMW_IMPLEMENTATION', default_value='rmw_cyclonedds_cpp')),
        DeclareLaunchArgument('map', description='Required saved occupancy-grid YAML'),
        DeclareLaunchArgument('world_path', default_value=os.path.join(
            sim, 'worlds', 'rf2o_2d.world')),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('goal_xy_tolerance', default_value='0.05'),
        OpaqueFunction(function=validate_world),
        # ================ Gazebo + 单线雷达（/scan_raw）================
        include('get_urdf_launch.py', {
            'robot': 'diff_robot_2d_laser_odom', 'world_path': LaunchConfiguration('world_path'),
            'gui': LaunchConfiguration('gazebo_gui'), 'rviz': 'false',
        }, package='get_urdf'),
        # ================ RF2O（rf2o_laser_odometry_node，/odom + 底盘 TF）================
        include('rf2o_laser_odometry.launch.py', {
            'laser_scan_topic': '/scan_raw', 'odom_topic': '/odom',
            'base_frame_id': 'base_footprint', 'odom_frame_id': 'odom',
            'publish_tf': 'true', 'use_sim_time': 'true',
        }, package='rf2o_laser_odometry'),
        # ================ 扫描等待 TF（scan_tf_gate_node，/scan）================
        include('scan_tf_gate.launch.py', {'use_sim_time': 'true'}, package='scan_tf_gate'),
        # ================ 加载已有地图 + AMCL 定位（map→odom）================
        include('localization_launch.py', {
            'map': LaunchConfiguration('map'), 'use_sim_time': 'true', 'autostart': 'true',
            'use_composition': 'False',
            'params_file': os.path.join(bringup, 'config', 'rf2o_localization_params.yaml'),
        }, package='nav2_bringup'),
        # ================ Nav2 规划与控制（四个服务器 + 生命周期管理）================
        include('nav2_online_launch.py', {
            'use_sim_time': 'true', 'autostart': 'true',
            'params_file': os.path.join(bringup, 'config', 'nav2_2d_exploration_params.yaml'),
            'goal_xy_tolerance': LaunchConfiguration('goal_xy_tolerance'),
        }),
        # ================ RViz 交互界面（rviz2，Nav2 Goal）================
        include('rf2o_nav2_rviz.launch.py', {'use_sim_time': 'true',
                'rviz_config': os.path.join(bringup, 'rviz', 'nav_rf2o.rviz')},
                condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
