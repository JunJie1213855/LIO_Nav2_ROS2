#!/usr/bin/env python3
"""Publish one echo of a Cartographer MultiEchoLaserScan as a LaserScan.

The Cartographer demonstration bags contain SICK MultiEchoLaserScan messages,
while RF2O and slam_toolbox consume sensor_msgs/LaserScan.  This adapter keeps
the acquisition stamp, frame, angular layout and range limits unchanged and
uses one echo per beam (the first echo by default).

RF2O treats only a zero range as missing (it does not test isfinite), so every
missing, non-finite or out-of-range beam is emitted as 0.0.  A range equal to
range_max is the SICK no-return sentinel in these bags and is also emitted as
0.0 unless drop_at_range_max:=false.
"""

from array import array
import math

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, MultiEchoLaserScan


class MultiEchoToLaserScan(Node):
    def __init__(self):
        super().__init__('multi_echo_to_laser_scan')
        self.input_topic = self.declare_parameter(
            'input_topic', '/horizontal_laser_2d').value
        self.output_topic = self.declare_parameter(
            'output_topic', '/scan_raw').value
        self.echo_index = int(self.declare_parameter('echo_index', 0).value)
        self.drop_at_range_max = bool(
            self.declare_parameter('drop_at_range_max', True).value)
        if self.echo_index < 0:
            raise ValueError('echo_index must be >= 0')

        self.publisher = self.create_publisher(
            LaserScan, self.output_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            MultiEchoLaserScan, self.input_topic, self.callback,
            qos_profile_sensor_data)

        self.scan_count = 0
        self.missing_echo_count = 0
        self.invalid_range_count = 0
        # Report on wall time: the bag clock pauses once playback finishes.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(10.0, self.report, clock=self.wall_clock)
        self.get_logger().info(
            f'{self.input_topic} (MultiEchoLaserScan) -> {self.output_topic} '
            f'(LaserScan), echo_index={self.echo_index}, '
            f'drop_at_range_max={self.drop_at_range_max}')

    def callback(self, msg):
        ranges = array('f', [0.0]) * len(msg.ranges)
        have_intensities = (
            len(msg.intensities) == len(msg.ranges) and len(msg.intensities) > 0)
        intensities = array('f', [0.0]) * len(msg.ranges) if have_intensities else array('f')
        low = msg.range_min
        high = msg.range_max
        echo_index = self.echo_index
        drop_at_max = self.drop_at_range_max

        for i, echo_group in enumerate(msg.ranges):
            echoes = echo_group.echoes
            if len(echoes) <= echo_index:
                self.missing_echo_count += 1
                continue
            value = echoes[echo_index]
            if (not math.isfinite(value) or value < low or value > high
                    or (drop_at_max and value >= high)):
                self.invalid_range_count += 1
                continue
            ranges[i] = value
            if have_intensities:
                echo_intensities = msg.intensities[i].echoes
                if len(echo_intensities) > echo_index:
                    intensities[i] = echo_intensities[echo_index]

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = intensities
        self.publisher.publish(out)
        self.scan_count += 1

    def report(self):
        self.get_logger().info(
            f'scans={self.scan_count}, missing_echo_beams={self.missing_echo_count}, '
            f'invalid_range_beams={self.invalid_range_count}')


def main(args=None):
    rclpy.init(args=args)
    node = MultiEchoToLaserScan()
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
