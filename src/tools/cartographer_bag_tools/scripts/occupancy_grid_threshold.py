#!/usr/bin/env python3
"""Normalize Cartographer's probability OccupancyGrid for HGVD exploration.

Cartographer's cartographer_occupancy_grid_node publishes an OccupancyGrid whose
free-space cells carry a probability in [0, 100] (for example 33), while unknown
cells are -1.  HGVD's explorer only treats an exact value 0 as free and values
>= occupied_threshold (default 65) as occupied (see explorer.cpp:
grid.push_back(value >= threshold_ ? 100 : (value == 0 ? 0 : -1))), so it sees
the robot's start cell (value 33) as unknown and refuses to start exploring.

This adapter subscribes to Cartographer's raw /map and publishes a normalized
copy on /map_hgvd with values: -1 unknown, 0 free, 100 occupied.  HGVD is pointed
at /map_hgvd via its map_topic launch argument; Nav2 and RViz keep consuming the
unmodified Cartographer /map.  The original HGVD algorithm/source is unchanged.
"""
from array import array

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from nav_msgs.msg import OccupancyGrid


class OccupancyGridThreshold(Node):
    def __init__(self):
        super().__init__('occupancy_grid_threshold')
        self.input_topic = self.declare_parameter('input_topic', '/map').value
        self.output_topic = self.declare_parameter('output_topic', '/map_hgvd').value
        self.occupied_threshold = int(
            self.declare_parameter('occupied_threshold', 65).value)
        if not 1 <= self.occupied_threshold <= 100:
            raise ValueError('occupied_threshold must be in [1, 100]')

        qos = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, self.output_topic, qos)
        self.subscription = self.create_subscription(
            OccupancyGrid, self.input_topic, self.callback, qos)
        self.messages = 0
        self.get_logger().info(
            f'{self.input_topic} -> {self.output_topic}: '
            f'unknown(<0) -> -1, 0<=value<{self.occupied_threshold} -> 0, '
            f'value>={self.occupied_threshold} -> 100')

    def callback(self, msg):
        threshold = self.occupied_threshold
        # HGVD expects: -1 unknown, 0 free, >=65 occupied. Map all finite free
        # probabilities (including Cartographer's typical 33) to 0 for HGVD only.
        normalized = array('b', (
            -1 if value < 0 else (100 if value >= threshold else 0)
            for value in msg.data))
        out = OccupancyGrid()
        out.header = msg.header
        out.info = msg.info
        out.data = normalized
        self.publisher.publish(out)
        self.messages += 1
        if self.messages == 1 or self.messages % 120 == 0:
            n_free = normalized.count(0)
            n_occ = normalized.count(100)
            n_unknown = normalized.count(-1)
            self.get_logger().info(
                f'maps={self.messages}, size={msg.info.width}x{msg.info.height}, '
                f'free(0)={n_free}, occupied(100)={n_occ}, unknown(-1)={n_unknown}')


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyGridThreshold()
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
