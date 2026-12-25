#!/usr/bin/env python3
"""Compress a 3D MID360 PointCloud2 into a z=0 planar PointCloud2 for Cartographer 2D.

Inputs:   /livox/lidar (raw Gazebo MID360 cloud, frame livox_frame) or
          /lidar_frame_pcd (sensor_scan_generation cloud, also livox_frame)
Output:   /cloud_2d (sensor_msgs/PointCloud2: x, y, z=0, intensity, same stamp/frame)

Only points inside the height window [min_height, max_height] in the input
(livox_frame) coordinate system and within [range_min, range_max] are kept.
This is the PointCloud2 counterpart of pointcloud_to_laserscan's height slice:
instead of producing sensor_msgs/LaserScan, it keeps every selected point and
flattens z to 0, producing a 2D point cloud that Cartographer 2D can consume
through points2 with num_point_clouds=1.

Note: Cartographer's LaserScan inputs (scan/echoes) are different message types
and are configured by num_laser_scans/num_multi_echo_laser_scans; this adapter
is for the num_point_clouds=1 path.
"""
from array import array

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

_DTYPE = {
    PointField.INT8: '<i1', PointField.UINT8: '<u1',
    PointField.INT16: '<i2', PointField.UINT16: '<u2',
    PointField.INT32: '<i4', PointField.UINT32: '<u4',
    PointField.FLOAT32: '<f4', PointField.FLOAT64: '<f8',
}


class PointCloudToCloud2D(Node):
    def __init__(self):
        super().__init__('pointcloud_to_cloud2d')
        self.input_topic = self.declare_parameter('input_topic', '/livox/lidar').value
        self.output_topic = self.declare_parameter('output_topic', '/cloud_2d').value
        self.input_frame = self.declare_parameter('input_frame', 'livox_frame').value
        self.min_height = float(self.declare_parameter('min_height', 0.3).value)
        self.max_height = float(self.declare_parameter('max_height', 2.0).value)
        self.range_min = float(self.declare_parameter('range_min', 0.05).value)
        self.range_max = float(self.declare_parameter('range_max', 40.0).value)
        if self.min_height > self.max_height:
            raise ValueError('min_height must be <= max_height')
        if self.range_min < 0.0 or self.range_max <= self.range_min:
            raise ValueError('require 0 <= range_min < range_max')

        # Default (reliable) publisher is required by cartographer_node's
        # PointCloud2 subscription; sensor-data QoS matches Gazebo/PCL inputs.
        self.publisher = self.create_publisher(PointCloud2, self.output_topic, 10)
        self.subscription = self.create_subscription(
            PointCloud2, self.input_topic, self.callback, qos_profile_sensor_data)
        self.messages = 0
        self.input_points = 0
        self.output_points = 0
        self.bad_frames = 0
        self.get_logger().info(
            f'{self.input_topic} (PointCloud2) -> {self.output_topic} (PointCloud2 z=0), '
            f'frame={self.input_frame}, height=[{self.min_height}, {self.max_height}], '
            f'range=[{self.range_min}, {self.range_max}]')

    def _field_array(self, msg, field, count, data, big_endian):
        dtype = _DTYPE.get(field.datatype)
        if dtype is None:
            raise ValueError(f'unsupported PointField datatype {field.datatype} for {field.name}')
        if big_endian:
            dtype = dtype.replace('<', '>')
        arr = np.ndarray(shape=(count,), dtype=dtype, buffer=data,
                         offset=field.offset, strides=(msg.point_step,))
        return arr.astype(np.float32)

    def callback(self, msg):
        if msg.header.frame_id != self.input_frame:
            self.bad_frames += 1
            if self.bad_frames == 1 or self.bad_frames % 50 == 0:
                self.get_logger().warning(
                    f'expected frame {self.input_frame!r}, got {msg.header.frame_id!r}; skipping')
            return
        if msg.width == 0 or msg.height == 0:
            return
        count = int(msg.width) * int(msg.height)
        fields = {f.name: f for f in msg.fields}
        if not all(name in fields for name in ('x', 'y', 'z')):
            self.get_logger().error(f'PointCloud2 missing x/y/z fields: {list(fields)}')
            return
        # Remove row padding so the strided per-field view sees width*height points.
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        row_bytes = int(msg.width) * int(msg.point_step)
        if int(msg.row_step) != row_bytes:
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                int(msg.height), int(msg.row_step))[:, :row_bytes]
            data = np.ascontiguousarray(rows).reshape(-1)
        else:
            data = raw
        try:
            x = self._field_array(msg, fields['x'], count, data, msg.is_bigendian)
            y = self._field_array(msg, fields['y'], count, data, msg.is_bigendian)
            z = self._field_array(msg, fields['z'], count, data, msg.is_bigendian)
            if 'intensity' in fields:
                intensity = self._field_array(msg, fields['intensity'], count, data, msg.is_bigendian)
            else:
                intensity = np.zeros(count, dtype=np.float32)
        except Exception as exc:
            self.get_logger().error(f'failed to parse PointCloud2: {exc}')
            return

        range_ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        radius = np.hypot(x, y)
        range_ok &= (radius >= self.range_min) & (radius <= self.range_max)
        height_ok = (z >= self.min_height) & (z <= self.max_height)
        mask = range_ok & height_ok

        out_points = np.empty((int(mask.sum()), 4), dtype='<f4')
        out_points[:, 0] = x[mask]
        out_points[:, 1] = y[mask]
        out_points[:, 2] = 0.0  # flatten the selected height slice into the XY plane
        out_points[:, 3] = intensity[mask]

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(out_points.shape[0])
        out.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        out.is_bigendian = False
        out.point_step = 16
        out.row_step = 16 * out.width
        out.is_dense = True
        out.data = array('B', out_points.tobytes())
        self.publisher.publish(out)

        self.messages += 1
        self.input_points += count
        self.output_points += out.width
        if self.messages == 1 or self.messages % 100 == 0:
            self.get_logger().info(
                f'messages={self.messages}, input_points={count}, output_points={out.width}, '
                f'total_out={self.output_points}')


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudToCloud2D()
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
