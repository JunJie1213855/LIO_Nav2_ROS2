"""Cartographer 2D for the get_urdf diff_robot_2d_laser_odom Gazebo simulation.

This launch is the pure-Cartographer replacement for the RF2O + ScanTF + slam_toolbox
stack in scripts/2dslam/mapping_rf2o_2dlidar_sim.sh:

  Gazebo /scan_raw (LaserScan, frame laser) -> cartographer_node (remap scan)
  Gazebo /imu (Imu, frame base_footprint/base_link) -> cartographer_node (remap imu)
  Gazebo /odom_sim (nav_msgs/Odometry) -> cartographer_node (remap odom, use_odometry=true)
  cartographer_node -> TF map->odom->base_footprint, /submap_list, /scan_matched_points2
  cartographer_occupancy_grid_node -> /map (OccupancyGrid)
  occupancy_grid_threshold_node -> /map_hgvd (HGVD-compatible 0/100/-1 normalization)
  tf_to_odom.py -> /odom (nav_msgs/Odometry) from Cartographer's odom->base_footprint TF

The current simulation URDF sets publish_odom_tf=false, so Cartographer's
provide_odom_frame=true (in cartographer_sim_2d.lua) owns the odom frame. It consumes
/odom_sim as the odometry prior and its own TF is bridged to /odom for Nav2.

scan_tf_gate is deliberately NOT in this launch: Cartographer consumes /scan_raw
directly. The main script starts scan_tf_gate only to republish /scan for Nav2/RViz/HGVD;
feeding gated scans into Cartographer would be circular because the gate waits for the
odom->laser TF that Cartographer only creates after receiving scans.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('cartographer_bag_tools'), 'config')
    use_sim_time = LaunchConfiguration('use_sim_time')

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        arguments=[
            '-configuration_directory', config_dir,
            '-configuration_basename', 'cartographer_sim_2d.lua',
        ],
        remappings=[
            ('scan', '/scan_raw'),
            ('imu', '/imu'),
            ('odom', '/odom_sim'),
        ],
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'resolution': 0.05,
            'publish_period_sec': 1.0,
        }],
    )

    # HGVD (explorer.cpp) treats only exact 0 as free, while Cartographer's raw
    # OccupancyGrid keeps probability values such as 33 for free cells. Publish a
    # normalized view for HGVD only; Nav2/RViz continue to use the raw /map.
    occupancy_grid_threshold_node = Node(
        package='cartographer_bag_tools',
        executable='occupancy_grid_threshold_node',
        name='occupancy_grid_threshold',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'input_topic': '/map',
            'output_topic': '/map_hgvd',
            'occupied_threshold': 65,
        }],
    )

    # Cartographer publishes only TF, not a /odom topic. Nav2's controller/velocity
    # smoother need nav_msgs/Odometry, so bridge Cartographer's odom->base_footprint TF.
    tf_to_odom_node = Node(
        package='nav2_planner_bringup',
        executable='tf_to_odom.py',
        name='tf_to_odometry',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        cartographer_node,
        occupancy_grid_node,
        occupancy_grid_threshold_node,
        tf_to_odom_node,
    ])
