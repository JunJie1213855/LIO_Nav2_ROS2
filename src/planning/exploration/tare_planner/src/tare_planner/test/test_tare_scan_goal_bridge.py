"""ROS integration check: startup buffering, TF, rate limiting and deduplication."""
import importlib.util
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def test_bridge():
    path = Path(__file__).resolve().parents[1] / 'scripts' / 'tare_scan_goal_bridge.py'
    spec = importlib.util.spec_from_file_location('tare_scan_goal_bridge', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init()
    bridge = module.TareScanGoalBridge()
    peer = rclpy.create_node('bridge_test_peer')
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(peer)
    received = []
    peer.create_subscription(PoseStamped, 'scan_goal', received.append, 10)
    broadcaster = StaticTransformBroadcaster(peer)
    transform = TransformStamped()
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'test_map'
    transform.transform.translation.x = 2.0
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)
    odom = Odometry()
    odom.header.frame_id = 'odom'

    def spin(seconds, odometry=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if odometry:
                bridge.on_odom(odom)
            executor.spin_once(timeout_sec=0.01)

    try:
        point = PointStamped()
        point.header.frame_id = 'test_map'
        point.point.x = 1.0
        point.point.z = 7.0
        bridge.on_waypoint(point)
        spin(0.3, odometry=False)
        assert not received, 'Must wait for odometry'
        spin(0.5)
        assert len(received) == 1
        assert abs(received[0].pose.position.x - 3.0) < 1e-6
        assert received[0].header.frame_id == 'odom'
        assert received[0].pose.orientation.w == 1.0
        assert received[0].pose.position.z == 0.25
        assert point.point.z == 7.0, 'Bridge must not modify the TARE input'
        point.point.x = 1.1
        bridge.on_waypoint(point)
        spin(1.1)
        assert len(received) == 1, 'Small repeated updates must not re-trigger SCAN'
        point.point.x = 2.0
        bridge.on_waypoint(point)
        spin(0.3)
        assert len(received) == 2
        point.point.x = 3.0
        bridge.on_waypoint(point)
        spin(0.2)
        assert len(received) == 2, 'Changed goals must respect update interval'
        spin(1.0)
        assert len(received) == 3
        spin(1.2, odometry=False)
        point.point.x = 4.0
        bridge.on_waypoint(point)
        spin(0.3, odometry=False)
        assert len(received) == 3, 'Stale odometry must block new goals'
        invalid = PointStamped()
        invalid.header.frame_id = 'odom'
        invalid.point.x = float('nan')
        bridge.on_waypoint(invalid)
        spin(0.3)
        assert len(received) == 4, 'Invalid waypoint must not replace pending valid one'
        assert abs(received[-1].pose.position.x - 6.0) < 1e-6
    finally:
        executor.shutdown()
        bridge.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()
