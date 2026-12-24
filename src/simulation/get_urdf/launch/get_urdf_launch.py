import math
import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    pkg_share_path = get_package_share_directory('get_urdf')

    # robot 参数: 选择 model/<robot>.urdf（默认 simple_car，可选 diff_robot_2d）
    robot = LaunchConfiguration('robot').perform(context)
    urdf_file_path = os.path.join(pkg_share_path, 'model', f'{robot}.urdf')

    with open(urdf_file_path, 'r') as infp:
        robot_desc = infp.read()

    # Optional ray-count overrides; zero keeps the selected robot's defaults.
    robot_xml = ET.fromstring(robot_desc)
    for axis in ('horizontal', 'vertical'):
        samples = int(LaunchConfiguration(f'lidar_{axis}_samples').perform(context))
        if samples < 0:
            raise ValueError(f'lidar_{axis}_samples must be zero or positive')
        if samples:
            elements = robot_xml.findall(
                f".//sensor[@type='ray']/ray/scan/{axis}/samples")
            if not elements:
                raise ValueError(f'No {axis} ray sensor samples in {robot}')
            for element in elements:
                element.text = str(samples)
    robot_desc = ET.tostring(robot_xml, encoding='unicode')

    rviz_config_path = os.path.join(pkg_share_path, 'rviz', 'nav2.rviz')
    world_path = os.path.abspath(LaunchConfiguration('world_path').perform(context))
    # map_scene_1 uses a scaled terrain mesh: surface at (0, 0) is about
    # z=1.225 m, reaching about 1.34 m under the simple_car wheels.
    # Keep a small clearance above the slope to reduce the initial drop.
    spawn_z = LaunchConfiguration('spawn_z').perform(context)
    if spawn_z.lower() == 'auto':
        spawn_z = '1.35' if os.path.basename(world_path) == 'map_scene_1.world' else '0.05'
    spawn_values = {
        '-x': LaunchConfiguration('spawn_x').perform(context),
        '-y': LaunchConfiguration('spawn_y').perform(context),
        '-z': spawn_z,
        '-Y': LaunchConfiguration('spawn_yaw').perform(context),
    }
    spawn_pose = []
    for flag, value in spawn_values.items():
        if not math.isfinite(float(value)):
            raise ValueError(f'Invalid spawn pose {flag}: {value}')
        spawn_pose.extend([flag, value])

    # Resolve package assets while retaining Gazebo's built-in shaders/materials.
    # Setting GAZEBO_RESOURCE_PATH replaces Gazebo's fallback system paths, even
    # when the parent terminal has not sourced /usr/share/gazebo/setup.sh.
    resource_paths = [pkg_share_path, os.path.dirname(os.path.dirname(world_path))]
    resource_paths.extend(filter(None, context.environment.get('GAZEBO_RESOURCE_PATH', '').split(os.pathsep)))
    install_prefix = context.environment.get('GAZEBO_INSTALL_PREFIX', '/usr')
    for path in [os.path.join(install_prefix, 'share', 'gazebo-11'),
                 '/usr/share/gazebo-11', '/usr/share/gazebo']:
        if os.path.isdir(path):
            resource_paths.append(path)
    gazebo_resource_path = os.pathsep.join(dict.fromkeys(resource_paths))

    # Ship the world assets with get_urdf; prefer the selected world's adjacent deps.
    model_paths = [
        os.path.join(os.path.dirname(world_path), 'deps'),
        os.path.join(pkg_share_path, 'worlds', 'deps'),
        os.path.join(pkg_share_path, 'models'),
    ]
    model_paths.extend(filter(None, context.environment.get('GAZEBO_MODEL_PATH', '').split(os.pathsep)))
    gazebo_model_path = os.pathsep.join(dict.fromkeys(
        path for path in model_paths if os.path.isdir(path)))

    return [
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', gazebo_resource_path),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),

        ExecuteProcess(
            cmd=['gazebo' if LaunchConfiguration('gui').perform(context).lower() == 'true' else 'gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
                 world_path],
            output='screen'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),

        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    name='urdf_spawner',
                    output='screen',
                    arguments=['-entity', robot, '-topic', 'robot_description',
                               '-timeout', '120.0'] + spawn_pose,
                    parameters=[{'use_sim_time': True}]
                )
            ]
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config_path],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]


def generate_launch_description():
    pkg_share_path = get_package_share_directory('get_urdf')
    default_world_path = os.path.join(pkg_share_path, 'worlds', 'test_world.world')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world_path',
            default_value=default_world_path,
            description='Gazebo 世界模型文件路径 (.world)'),

        DeclareLaunchArgument(
            'robot',
            default_value='simple_car',
            description='URDF 模型名（model/<robot>.urdf），例如 diff_robot_2d'),

        DeclareLaunchArgument('spawn_x', default_value='0.0', description='出生点 X (m)'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='出生点 Y (m)'),
        DeclareLaunchArgument('spawn_z', default_value='auto',
                              description='出生点 Z (m)；auto: map1 为 1.35，其余为 0.05'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='出生朝向 (rad)'),

        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo GUI'),
        DeclareLaunchArgument('lidar_horizontal_samples', default_value='0',
                              description='Horizontal rays; 0 keeps URDF default'),
        DeclareLaunchArgument('lidar_vertical_samples', default_value='0',
                              description='Vertical rays; 0 keeps URDF default'),

        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='是否启动 RViz2'),

        OpaqueFunction(function=launch_setup),
    ])
