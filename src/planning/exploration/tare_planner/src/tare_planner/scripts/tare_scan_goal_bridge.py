#!/usr/bin/env python3
"""Convert TARE waypoints to SCAN manual goals, in the odometry frame."""
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_geometry_msgs import do_transform_point


class TareScanGoalBridge(Node):
    def __init__(self):
        super().__init__('tare_scan_goal_bridge')
        self.frame = self.declare_parameter('planning_frame', 'odom').value
        self.goal_height = self.declare_parameter('goal_height', 0.25).value
        self.interval = self.declare_parameter('min_goal_interval', 1.0).value
        self.delta = self.declare_parameter('goal_change_distance', 0.3).value
        self.odom_timeout = self.declare_parameter('odom_timeout', 1.0).value
        if not math.isfinite(self.goal_height):
            raise ValueError('goal_height must be finite')
        if not self.frame or any(not math.isfinite(v) or v <= 0 for v in
                                 (self.interval, self.delta, self.odom_timeout)):
            raise ValueError('Frame must be nonempty and thresholds positive and finite')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = None
        self.last_goal = None
        self.last_sent = None
        self.last_odom = None
        self.publisher = self.create_publisher(PoseStamped, 'scan_goal', 1)
        self.create_subscription(PointStamped, '/way_point', self.on_waypoint, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def on_odom(self, msg):
        if msg.header.frame_id == self.frame:
            self.last_odom = self.get_clock().now()

    def on_waypoint(self, msg):
        p = msg.point
        if not msg.header.frame_id or not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.get_logger().warning('Ignoring waypoint with invalid coordinates or empty frame')
            return
        self.pending = msg

    def tick(self):
        now = self.get_clock().now()
        if self.last_sent is not None and now < self.last_sent:
            self.last_sent = self.last_goal = self.last_odom = None
        if self.pending is None or self.last_odom is None:
            return
        age = (now - self.last_odom).nanoseconds * 1e-9
        if age < 0 or age > self.odom_timeout or not self.publisher.get_subscription_count():
            return
        if self.last_sent is not None and (now - self.last_sent).nanoseconds * 1e-9 < self.interval:
            return
        point = self.pending
        if point.header.frame_id != self.frame:
            try:
                transform = self.buffer.lookup_transform(
                    self.frame, point.header.frame_id, rclpy.time.Time())
                point = do_transform_point(point, transform)
            except TransformException as exc:
                self.get_logger().warning(f'Waiting for waypoint transform: {exc}', throttle_duration_sec=5.0)
                return
        xy = (point.point.x, point.point.y)
        if self.last_goal is not None and math.hypot(
                xy[0] - self.last_goal[0], xy[1] - self.last_goal[1]) < self.delta:
            return
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.header.stamp = now.to_msg()
        goal.pose.position.x, goal.pose.position.y = xy
        goal.pose.orientation.w = 1.0
        # Match SCAN's current manual-target planning plane after transforming XY.
        # Do not modify the incoming TARE message or its exploration viewpoint.
        goal.pose.position.z = self.goal_height
        self.publisher.publish(goal)
        self.last_goal, self.last_sent = xy, now
        self.get_logger().info(f'SCAN goal: ({xy[0]:.2f}, {xy[1]:.2f}) [{self.frame}]')


def main(args=None):
    rclpy.init(args=args)
    node = TareScanGoalBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
