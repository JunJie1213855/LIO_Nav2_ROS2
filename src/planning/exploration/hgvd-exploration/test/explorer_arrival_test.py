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
node = rclpy.create_node('test_hgvd_automatic_handoff')
goals, finished, overlap = [], [], []
position = [1., 1.]
lock = threading.Lock()
def accept(req):
    with lock:
        if len(goals) != len(finished): overlap.append(True)
        goals.append((req.pose.pose.position.x, req.pose.pose.position.y))
        if len(goals) <= 3:
            position[:] = [goals[-1][0] + .07, goals[-1][1]]
    return GoalResponse.ACCEPT
def execute(handle):
    while rclpy.ok() and not handle.is_cancel_requested: time.sleep(.02)
    time.sleep(.3)  # New dispatch must wait for this terminal result.
    with lock: finished.append(True)
    if rclpy.ok(): handle.canceled()
    return NavigateToPose.Result()
server = ActionServer(node, NavigateToPose, 'navigate_to_pose', execute,
    goal_callback=accept, cancel_callback=lambda h: CancelResponse.ACCEPT,
    callback_group=ReentrantCallbackGroup())
pub = node.create_publisher(OccupancyGrid, 'map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
tf = TransformBroadcaster(node)
def publish():
    m = OccupancyGrid(); m.header.frame_id = 'map'; m.header.stamp = node.get_clock().now().to_msg()
    m.info.resolution = .1; m.info.width = 100; m.info.height = 70; m.info.origin.orientation.w = 1.
    m.data = [0 if 0 < x < 70 and 0 < y < 69 else -1 for y in range(70) for x in range(100)]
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
            '-p', 'goal_min_duration_s:=100.0', '-p', 'min_unknown_region_cells:=0',
            '-p', 'exploration_arrival_hold_s:=0.3', '-p', 'exploration_progress_timeout_s:=1.5'], stdout=out, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+20
            while time.monotonic()<deadline and len(goals)<5: executor.spin_once(timeout_sec=.05)
            text = logfile.read_text()
            assert len(goals)>=5, (goals, text)
            assert not overlap, ('dispatched before previous terminal result', text)
            assert text.count('exploration point reached')>=3, text
            assert 'no distance progress' in text, text
            assert goals[3] != goals[4], ('stalled goal immediately reused', goals)
            print('PASS: three autonomous arrivals, delayed cancel acknowledgment, stalled-goal exclusion and fifth dispatch')
        finally:
            proc.terminate(); proc.wait(timeout=5)
            server.destroy(); node.destroy_node(); rclpy.shutdown(); executor.shutdown(timeout_sec=2)
