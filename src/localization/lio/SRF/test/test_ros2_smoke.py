"""ROS 2 integration checks using deterministic room scans, without robot hardware."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


@pytest.fixture
def harness():
    previous = {'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID')}
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    node = rclpy.create_node('laser_odometry_integration_test')
    processes = []

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, until-time.monotonic())))

    def wait(predicate, seconds=6.0):
        until = time.monotonic() + seconds
        while not predicate() and time.monotonic() < until:
            spin(0.04)
        assert predicate(), 'Timed out waiting for ROS discovery or output'

    def start(package, executable, *parameters):
        path = Path(get_package_prefix(package)) / 'lib' / package / executable
        log = tempfile.TemporaryFile(mode='w+')
        command = [str(path), '--ros-args']
        for parameter in parameters:
            command.extend(['-p', parameter])
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        processes.append((process, log))
        return process

    try:
        yield node, spin, wait, start
    finally:
        failures = []
        for process, log in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    failures.append('Node did not shut down on SIGINT')
            if process.returncode != 0:
                log.seek(0)
                failures.append(log.read())
            log.seek(0)
            print(log.read()[-8000:])
            log.close()
        node.destroy_node()
        rclpy.shutdown()
        for name, value in previous.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value
        assert not failures, '\n'.join(failures)


def room_scan(stamp, x=0.0, center=0.0):
    scan = LaserScan()
    scan.header.frame_id = 'test_laser'
    scan.header.stamp.sec = int(stamp)
    scan.header.stamp.nanosec = round((stamp-int(stamp))*1e9)
    scan.angle_min = -math.pi + center
    scan.angle_increment = 2*math.pi/360
    scan.angle_max = scan.angle_min + 360*scan.angle_increment
    scan.range_min = 0.05
    scan.range_max = 30.0
    scan.scan_time = 0.1
    # Real scanner extrinsic relative to the base: x=0.2, y=-0.1, yaw=0.1.
    sensor_x, sensor_y = x+0.2, -0.1
    ranges = []
    for i in range(361):
        angle = scan.angle_min + i*scan.angle_increment + 0.1
        c, s = math.cos(angle), math.sin(angle)
        distances = []
        for wall_x in (-5.0, 7.0):
            if abs(c) > 1e-8:
                t = (wall_x-sensor_x)/c
                if t > 0 and -4 <= sensor_y+t*s <= 6:
                    distances.append(t)
        for wall_y in (-4.0, 6.0):
            if abs(s) > 1e-8:
                t = (wall_y-sensor_y)/s
                if t > 0 and -5 <= sensor_x+t*c <= 7:
                    distances.append(t)
        ranges.append(min(distances))
    scan.ranges = ranges
    return scan


def send_extrinsic(node):
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = 'test_base'
    transform.child_frame_id = 'test_laser'
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.translation.x = 0.2
    transform.transform.translation.y = -0.1
    transform.transform.rotation.z = math.sin(0.05)
    transform.transform.rotation.w = math.cos(0.05)
    broadcaster.sendTransform(transform)
    return broadcaster


@pytest.mark.parametrize('package,mode', [
    ('srf_laser_odometry', 'CS'), ('srf_laser_odometry', 'KS'),
    ('srf_laser_odometry', 'HYBRID'), ('rf2o_laser_odometry', None),
])
def test_planar_odometry(harness, package, mode):
    node, spin, wait, start = harness
    received, transforms = [], []
    odom_sub = node.create_subscription(Odometry, '/test_odom', received.append, 10)
    tf_sub = node.create_subscription(TFMessage, '/tf', transforms.append, 10)
    publisher = node.create_publisher(LaserScan, '/test_scan', qos_profile_sensor_data)
    clock_publisher = node.create_publisher(Clock, '/clock', 10)
    params = ['laser_scan_topic:=/test_scan', 'odom_topic:=/test_odom',
              'base_frame_id:=test_base', 'odom_frame_id:=test_odom_frame',
              'init_pose_from_topic:=""', 'publish_tf:=true', 'use_sim_time:=true']
    if mode:
        params += ['operation_mode:='+mode]
    else:
        params += ['freq:=40.0']
    process = start(package, package+'_node', *params)
    wait(lambda: publisher.get_subscription_count() > 0)
    spin(1.0)
    # Missing TF must keep the node alive and defer initialization.
    def send(index, x=0.0):
        scan = room_scan(100.0+index*0.1, x=x, center=0.25)
        clock = Clock()
        clock.clock = scan.header.stamp
        clock_publisher.publish(clock)
        publisher.publish(scan)
        spin(0.06)
        assert process.poll() is None
        return scan

    for i in range(3):
        send(i)
    assert not received
    broadcaster = send_extrinsic(node)
    spin(0.3)
    for i in range(3, 13):
        send(i)
    wait(lambda: len(received) >= 3)
    stationary = received[-1].pose.pose.position
    assert math.hypot(stationary.x, stationary.y) < 0.03
    for i in range(13, 43):
        scan = send(i, x=(i-12)*0.01)
    spin(0.2)
    wait(lambda: received[-1].header.stamp.sec == scan.header.stamp.sec and
         received[-1].header.stamp.nanosec == scan.header.stamp.nanosec)
    final = received[-1]
    assert abs(final.pose.pose.position.x-0.3) < 0.08, final
    assert abs(final.pose.pose.position.y) < 0.05, final
    for odom in received:
        p, q, v = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
        assert all(math.isfinite(value) for value in (p.x, p.y, q.z, q.w, v.linear.x, v.angular.z))
        assert abs(q.z*q.z+q.w*q.w-1.0) < 1e-5
        assert odom.header.frame_id == 'test_odom_frame'
        assert odom.child_frame_id == 'test_base'
    assert any(t.header.frame_id == 'test_odom_frame' and t.child_frame_id == 'test_base'
               and t.header.stamp.sec >= 100
               for message in transforms for t in message.transforms)
    if mode:
        # Invalid ranges, changed geometry and repeated timestamps must not publish or crash.
        count = len(received)
        publisher.publish(scan)
        bad = room_scan(110.0)
        bad.ranges = [float('nan')]*361
        publisher.publish(bad)
        spin(0.1)
        bad = room_scan(111.0)
        bad.ranges = [1.0]
        publisher.publish(bad)
        spin(0.1)
        assert process.poll() is None
        assert len(received) == count
    print(f'{package} {mode}: {len(received)} outputs, final x={final.pose.pose.position.x:.4f}')


def test_text_export(harness, tmp_path):
    node, spin, wait, start = harness
    filename = tmp_path / 'poses.txt'
    names = ['gt_odom_topic', 'srf_cs_odom_topic', 'srf_ks_odom_topic',
             'srf_hybrid_odom_topic', 'csm_odom_topic', 'psm_odom_topic']
    topics = ['/test_stream_'+str(i) for i in range(6)]
    publishers = [node.create_publisher(Odometry, topic, 10) for topic in topics]
    start('srf_laser_odometry', 'srf_to_txt_node', 'output_file:='+str(filename),
          'scan_frequency:=20.0', 'laser_decimation:=2',
          *(name+':='+topic for name, topic in zip(names, topics)))
    wait(lambda: all(pub.get_subscription_count() > 0 for pub in publishers))
    for i, pub in enumerate(publishers):
        msg = Odometry()
        msg.pose.pose.position.x = float(i+1)
        msg.pose.pose.orientation.w = 1.0
        pub.publish(msg)
        spin(0.1)
    wait(lambda: filename.exists() and len(filename.read_text().splitlines()) >= 2)
    values = [float(value) for value in filename.read_text().splitlines()[1].split()]
    assert len(values) == 19
    assert values[0] == 10.0
    assert values[1::3] == [1, 2, 3, 4, 5, 6]
