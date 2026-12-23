import os,time,subprocess,math
import rclpy
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from ament_index_python.packages import get_package_prefix
from pathlib import Path


def check_active_goal(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = str(80 + os.getpid() % 120)
    rclpy.init();node=rclpy.create_node('fake_navigation_for_hgvd_test');goals=[];cancels=[]
    def accept(req):goals.append(req.pose);return GoalResponse.ACCEPT
    def cancel(handle):cancels.append(handle);return CancelResponse.ACCEPT
    def execute(handle):
     while rclpy.ok() and not handle.is_cancel_requested:time.sleep(.02)
     if rclpy.ok():handle.canceled()
     return NavigateToPose.Result()
    server=ActionServer(node,NavigateToPose,'navigate_to_pose',execute_callback=execute,goal_callback=accept,cancel_callback=cancel)
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    pub=node.create_publisher(OccupancyGrid,'map',q);tf=StaticTransformBroadcaster(node)
    t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.translation.x=1.;t.transform.translation.y=1.;t.transform.rotation.w=1.;tf.sendTransform(t)
    width=60;origin=0.;blocked=None
    def publish():
     m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg();m.info.resolution=.1;m.info.width=width;m.info.height=40;m.info.origin.position.x=origin;m.info.origin.orientation.w=1.
     m.data=[0 if 0<=origin+(x+.5)*.1<4. and 0<y<39 else -1 for y in range(40) for x in range(width)]
     if blocked:
      ix=int((blocked.position.x-origin)/.1);iy=int(blocked.position.y/.1)
      for y in range(iy-1,iy+2):
       for x in range(ix-1,ix+2):
        if 0<=x<width and 0<=y<40:m.data[y*width+x]=100
     pub.publish(m)
    node.create_timer(.2,publish);ex=MultiThreadedExecutor(num_threads=4);ex.add_node(node)
    log=(tmp_path / 'explorer.log').open('w')
    proc=subprocess.Popen([str(Path(get_package_prefix('hgvd_exploration')) / 'lib/hgvd_exploration/hgvd_explorer'),'--ros-args','-p','use_sim_time:=false','-p','robot_base_frame:=base_footprint','-p','planning_period_s:=0.1','-p','min_unknown_region_cells:=0','-p','obstacle_clearance_m:=0.1','-p','goal_min_duration_s:=15.0'],stdout=log,stderr=subprocess.STDOUT)
    def spin(seconds,condition=None):
     end=time.monotonic()+seconds
     while time.monotonic()<end:
      ex.spin_once(timeout_sec=.05)
      if condition and condition():return True
     return False
    try:
     assert spin(15,lambda:len(goals)>0),'No initial goal'
     first=goals[0];print('initial goal',first.pose.position.x,first.pose.position.y,flush=True)
     width=80;origin=-.5
     spin(3)
     assert len(goals)==1 and len(cancels)==0,('Map growth canceled goal',len(goals),len(cancels))
     print('PASS map resize/origin shift preserved active world-space goal',flush=True)
     blocked=first.pose
     assert spin(4,lambda:len(cancels)>0),'Unsafe goal was not canceled'
     print('PASS newly occupied target is canceled',flush=True)
    finally:
     proc.terminate();proc.wait(timeout=5)
     server.destroy();node.destroy_node();rclpy.shutdown();ex.shutdown(timeout_sec=2);log.close()


if __name__ == '__main__':
    import tempfile
    with tempfile.TemporaryDirectory(prefix='hgvd-goal-test-') as directory:
        check_active_goal(Path(directory))
