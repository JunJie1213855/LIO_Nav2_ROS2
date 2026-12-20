#!/usr/bin/env python3
"""Release scans only once their original timestamp can be transformed into odom."""
from collections import deque
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class ScanTfGate(Node):
    def __init__(self):
        super().__init__('scan_tf_gate')
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.max_wait = self.declare_parameter('max_wait', 1.0).value
        self.max_pending = self.declare_parameter('max_pending', 20).value
        self.pending = deque()
        self.last_stamp = None
        self.released = 0
        self.dropped = 0
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.scan, qos_profile_sensor_data)
        # Wall clock timeout remains bounded even if Gazebo is paused.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.005, self.flush, clock=self.wall_clock)
        self.create_timer(10.0, self.report, clock=self.wall_clock)

    def scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.last_stamp is not None and stamp == self.last_stamp:
            return
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.pending.clear()
            self.buffer.clear()
        self.last_stamp = stamp
        if len(self.pending) >= self.max_pending:
            self.pending.popleft()
            self.dropped += 1
        self.pending.append((time.monotonic(), msg))
        self.flush()

    def flush(self):
        while self.pending:
            received, msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            if self.buffer.can_transform(self.odom_frame, msg.header.frame_id, stamp):
                self.publisher.publish(msg)  # Preserve frame, ranges and acquisition stamp.
                self.pending.popleft()
                self.released += 1
            elif time.monotonic() - received > self.max_wait:
                self.pending.popleft()
                self.dropped += 1
            else:
                break

    def report(self):
        self.get_logger().info(
            f'scans released={self.released}, expired/overflow={self.dropped}, pending={len(self.pending)}')


def main():
    rclpy.init()
    node = ScanTfGate()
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
