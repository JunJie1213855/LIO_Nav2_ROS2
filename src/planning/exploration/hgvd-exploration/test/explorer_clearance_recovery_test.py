"""ROS action contract tests for HGVD near-obstacle recovery (no simulator)."""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster


def run(case):
    os.environ['ROS_DOMAIN_ID'] = str(80 + os.getpid() % 120)
    rclpy.init()
    node = rclpy.create_node('clearance_recovery_test')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    calls, nav_goals = [], []
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_footprint'
    transform.transform.rotation.w = 1.0
    transform.transform.translation.x = 1.05
    transform.transform.translation.y = 1.05
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(transform)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    publisher = node.create_publisher(OccupancyGrid, 'map', qos)

    def publish_map():
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.info.resolution = 0.1
        msg.info.width, msg.info.height = 60, 40
        msg.info.origin.orientation.w = 1.0
        msg.data = [0 if x < 45 else -1 for y in range(40) for x in range(60)]
        msg.data[10 * 60 + (10 if case == 'occupied' else 12)] = 100
        publisher.publish(msg)

    timer = node.create_timer(0.2, publish_map)

    def state(request, response):
        response.current_state.id = 3
        return response

    service = node.create_service(GetState, 'behavior_server/get_state', state)

    def recovery(handle, name, action):
        calls.append((name, handle.request.target.x, handle.request.speed))
        turned = any(c[0] == 'left' for c in calls)
        success = (case == 'backup' or (case == 'fallback' and name == 'forward') or
                   (case == 'turn_retreat' and turned and name == 'backup') or
                   (case == 'no_gain' and name == 'backup'))
        if success:
            if case != 'no_gain' or turned:
                transform.transform.translation.x = 0.5
                broadcaster.sendTransform(transform)
            handle.succeed()
        else:
            handle.abort()
        return action.Result()

    backup = ActionServer(node, BackUp, 'backup',
                          execute_callback=lambda h: recovery(h, 'backup', BackUp))
    forward = ActionServer(node, DriveOnHeading, 'drive_on_heading',
                           execute_callback=lambda h: recovery(h, 'forward', DriveOnHeading))

    def navigate(handle):
        nav_goals.append(handle.request)
        while rclpy.ok() and not handle.is_cancel_requested:
            time.sleep(0.02)
        if rclpy.ok():
            handle.canceled()
        return NavigateToPose.Result()

    def turn(handle):
        calls.append(('left' if handle.request.target_yaw > 0 else 'right',
                      handle.request.target_yaw, 0.0))
        if case in ('turn_retreat', 'no_gain'):
            handle.succeed()
        else:
            handle.abort()
        return Spin.Result()

    spin = ActionServer(node, Spin, 'spin', execute_callback=turn)

    navigation = ActionServer(node, NavigateToPose, 'navigate_to_pose',
                              execute_callback=navigate,
                              cancel_callback=lambda h: CancelResponse.ACCEPT)
    executable = Path(get_package_prefix('hgvd_exploration')) / 'lib/hgvd_exploration/hgvd_explorer'
    with tempfile.TemporaryDirectory(prefix='hgvd-clearance-') as directory:
        with (Path(directory) / 'explorer.log').open('w') as log:
            command = [str(executable), '--ros-args']
            for key, value in {
                'robot_base_frame': 'base_footprint', 'planning_period_s': '0.1',
                'min_unknown_region_cells': '0', 'obstacle_clearance_m': '0.3',
                'near_obstacle_recovery': 'true',
                'recovery_max_attempts': '6' if case in ('turn_retreat', 'no_gain') else '4' if case == 'blocked_turn' else '2',
                'recovery_cooldown_s': '30.0',
            }.items():
                command += ['-p', key + ':=' + value]
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            try:
                start = time.monotonic()
                duration = 12 if case in ('turn_retreat', 'no_gain') else 8 if case in ('backup', 'fallback', 'blocked_turn') else 5
                while time.monotonic() - start < duration:
                    executor.spin_once(timeout_sec=0.05)
                    if nav_goals and case in ('backup', 'fallback', 'turn_retreat', 'no_gain'):
                        break
                if case == 'occupied':
                    assert not calls and not nav_goals, (calls, nav_goals)
                elif case == 'blocked_turn':
                    assert [c[0] for c in calls] == ['backup', 'forward', 'left', 'right'], calls
                    assert not nav_goals
                elif case == 'exhausted':
                    assert [c[0] for c in calls] == ['backup', 'forward'], calls
                    assert not nav_goals
                else:
                    expected = ['backup'] if case == 'backup' else ['backup', 'forward', 'left', 'backup'] if case in ('turn_retreat', 'no_gain') else ['backup', 'forward']
                    assert [c[0] for c in calls] == expected, calls
                    assert nav_goals, 'Exploration did not resume after reaching safe clearance'
                for name, distance, speed in calls:
                    if name in ('left', 'right'):
                        assert 0 < abs(distance) <= 0.3
                        continue
                    assert abs(distance) <= 0.15 and 0 < speed <= 0.03
                    assert (distance < 0) == (name == 'backup')
                print('PASS', case, calls, 'navigation goals', len(nav_goals), flush=True)
            finally:
                process.terminate()
                process.wait(timeout=5)
                navigation.destroy()
                backup.destroy()
                forward.destroy()
                spin.destroy()
                node.destroy_node()
                rclpy.shutdown()
                executor.shutdown(timeout_sec=2)


if __name__ == '__main__':
    run(sys.argv[1])
