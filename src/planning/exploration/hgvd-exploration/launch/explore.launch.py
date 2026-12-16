"""Launch the HGVD explorer alongside an existing SLAM and Nav2 stack."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import to_parameters_list


PARAMETER_ARGUMENTS = {
    'use_sim_time': (bool, 'Use the simulation clock'),
    'map_topic': (str, 'Occupancy grid topic'),
    'visualize': (bool, 'Publish HGVD marker topics'),
    'timing_csv': (str, 'Record stage timings to a new CSV file'),
    'robot_base_frame': (str, 'Robot base TF frame'),
    'navigate_action': (str, 'Nav2 action name'),
    'navigation_enabled': (bool, 'Send Nav2 goals; set false to preview HGVD only'),
    'return_to_start': (bool, 'Return to the initial pose when no eligible exploration goal remains'),
    'unknown_start_search_m': (float, 'Search radius for a free cell near an unknown robot pose'),
    'min_goal_distance_m': (float, 'Minimum viewpoint distance from the robot in meters'),
    'min_unknown_region_cells': (int, 'Minimum number of 4-connected unknown cells per region'),
    'obstacle_clearance_m': (float, 'Minimum distance from an occupied cell center for HGVD traversal'),
}


def launch_explorer(context):
    filename = LaunchConfiguration('params_file').perform(context)
    parameter_files = [Path(filename).expanduser().resolve(strict=True)] if filename else []
    namespace = context.launch_configurations.get('ros_namespace') or '/'
    overrides = {}
    for name, (value_type, _) in PARAMETER_ARGUMENTS.items():
        argument = LaunchConfiguration(name)
        if argument.perform(context) != '':
            overrides[name] = ParameterValue(argument, value_type=value_type).evaluate(context)

    parameters = parameter_files.copy()
    if overrides:
        parameters.append(overrides)
    actions = [Node(
        package='hgvd_exploration',
        executable='hgvd_explorer',
        name='hgvd_explorer',
        namespace=namespace,
        output='screen',
        parameters=parameters,
    )]

    if IfCondition(LaunchConfiguration('rviz')).evaluate(context):
        # RViz needs the same clock and map topic as the explorer.
        effective_parameters = {'use_sim_time': False, 'map_topic': '/map'}
        effective_parameters.update({
            parameter.name: parameter.value
            for parameter in to_parameters_list(context, 'hgvd_explorer', namespace, parameter_files)
        })
        effective_parameters.update(overrides)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('hgvd_exploration'), 'launch', 'rviz.launch.py',
            ])),
            launch_arguments={
                'use_sim_time': str(effective_parameters['use_sim_time']).lower(),
                'map_topic': effective_parameters['map_topic'],
            }.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='',
                              description='Optional HGVD ROS parameter YAML file'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Open the HGVD RViz visualization'),
        *[
            DeclareLaunchArgument(name, default_value='', description=description)
            for name, (_, description) in PARAMETER_ARGUMENTS.items()
        ],
        OpaqueFunction(function=launch_explorer),
    ])
