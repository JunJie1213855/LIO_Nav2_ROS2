from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('laser_scan_topic', default_value='/scan'),
        DeclareLaunchArgument('odom_topic', default_value='/odom_rf2o'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('base_frame_id', default_value='base_link'),
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        DeclareLaunchArgument('init_pose_from_topic', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('freq', default_value='20.0'),
        # ================ RF2O 算法节点：C++ CLaserOdometry2DNode.cpp ================
        # 订阅 laser_scan_topic；发布 odom_topic，可选广播 odom→base TF。
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', output="screen", parameters=[{
                 'laser_scan_topic': ParameterValue(LaunchConfiguration('laser_scan_topic'), value_type=str),
                 'odom_topic': ParameterValue(LaunchConfiguration('odom_topic'), value_type=str),
                 'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool),
                 'base_frame_id': ParameterValue(LaunchConfiguration('base_frame_id'), value_type=str),
                 'odom_frame_id': ParameterValue(LaunchConfiguration('odom_frame_id'), value_type=str),
                 'init_pose_from_topic': ParameterValue(LaunchConfiguration('init_pose_from_topic'), value_type=str),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'freq': ParameterValue(LaunchConfiguration('freq'), value_type=float),
             }]),
    ])
