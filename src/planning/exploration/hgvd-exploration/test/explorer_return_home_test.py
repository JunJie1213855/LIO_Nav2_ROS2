"""Exercise terminal result ordering and autonomous exploration handoff."""
import os
import time
import threading
import subprocess
import tempfile
from pathlib import Path
os.environ['ROS_DOMAIN_ID'] = str(80 + os.getpid() % 120)
import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from ament_index_python.packages import get_package_prefix

rclpy.init()
node = rclpy.create_node('test_hgvd_return_home')
goals, finished, overlap = [], [], []
position = [1., 1.]
lock = threading.Lock()
def accept(req):
    with lock:
        if len(goals) != len(finished): overlap.append(True)
        goals.append((req.pose.pose.position.x, req.pose.pose.position.y))
    return GoalResponse.ACCEPT
def execute(handle):
    time.sleep(.3)
    with lock:
        number = len(goals)
        if number == 1: position[:] = goals[0]
        finished.append(True)
    if number == 2: handle.abort()  # Verify retry keeps the original home.
    else: handle.succeed()
    return NavigateToPose.Result()
server = ActionServer(node, NavigateToPose, 'navigate_to_pose', execute,
    goal_callback=accept, cancel_callback=lambda h: CancelResponse.ACCEPT,
    callback_group=ReentrantCallbackGroup())
pub = node.create_publisher(OccupancyGrid, 'map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
tf = TransformBroadcaster(node)
def publish():
    m = OccupancyGrid(); m.header.frame_id = 'map'; m.header.stamp = node.get_clock().now().to_msg()
    m.info.resolution = .1; m.info.width = 100; m.info.height = 70; m.info.origin.orientation.w = 1.
    m.data = [(0 if 0 < x < 99 and 0 < y < 69 else 100) if finished else (0 if 0 < x < 70 and 0 < y < 69 else -1) for y in range(70) for x in range(100)]
    pub.publish(m)
    t = TransformStamped(); t.header = m.header; t.child_frame_id = 'base_footprint'
    t.transform.translation.x, t.transform.translation.y = position
    t.transform.rotation.w = 1.; tf.sendTransform(t)
node.create_timer(.05, publish)
executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
with tempfile.TemporaryDirectory() as directory:
    logfile = Path(directory)/'explorer.log'
    with logfile.open('w') as out:
        proc = subprocess.Popen([str(Path(get_package_prefix('hgvd_exploration'))/'lib/hgvd_exploration/hgvd_explorer'), '--ros-args',
            '-p', 'robot_base_frame:=base_footprint', '-p', 'planning_period_s:=0.1',
            '-p', 'return_to_start:=true', '-p', 'failed_goal_retry_s:=0.3', '-p', 'goal_min_duration_s:=100.0', '-p', 'min_unknown_region_cells:=0',
            '-p', 'exploration_arrival_hold_s:=0.3', '-p', 'exploration_progress_timeout_s:=1.5'], stdout=out, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+20
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.05)
                if 'Returned to the start pose' in logfile.read_text(): break
            # Verify successful home arrival does not dispatch more exploration goals.
            end = time.monotonic()+1
            while time.monotonic()<end: executor.spin_once(timeout_sec=.05)
            text = logfile.read_text()
            assert len(goals)==3, (goals, text)
            assert not overlap, text
            assert goals[1] == (1., 1.) and goals[2] == (1., 1.), (goals, text)
            assert goals[0] != goals[1], goals
            assert 'No eligible HGVD goal; returning' in text, text
            assert 'Return failed; will retry' in text, text
            assert 'Returned to the start pose' in text, text
            print('PASS: no viewpoints after exploration -> original home -> failed return retry -> successful home -> no further dispatch')
        finally:
            proc.terminate(); proc.wait(timeout=5)
            server.destroy(); node.destroy_node(); rclpy.shutdown(); executor.shutdown(timeout_sec=2)
