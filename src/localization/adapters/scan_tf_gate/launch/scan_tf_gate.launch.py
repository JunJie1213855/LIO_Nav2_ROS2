from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = [('use_sim_time', 'true'), ('input_scan', '/scan_raw'),
                ('output_scan', '/scan'), ('odom_frame', 'odom')]
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults],
        # ================ 扫描中间层节点：scripts/scan_tf_gate.py ================
        # 等待原扫描时间戳的 TF 后转发 LaserScan；不修改位姿或扫描时间戳。
        Node(package='scan_tf_gate', executable='scan_tf_gate_node', output='screen',
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                          'odom_frame': LaunchConfiguration('odom_frame')}],
             remappings=[('/scan_raw', LaunchConfiguration('input_scan')),
                         ('/scan', LaunchConfiguration('output_scan'))]),
    ])
