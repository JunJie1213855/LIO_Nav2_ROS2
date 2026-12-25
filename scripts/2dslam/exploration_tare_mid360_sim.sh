#!/usr/bin/env bash
# Gazebo + FAST-LIO + TARE-Planner 自主探索一键启动
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESS=tare
LOCAL_PLANNER=${LOCAL_PLANNER:-scan}
case "$LOCAL_PLANNER" in
  scan) TARE_LAUNCH=tare_scan_lio_launch.py ;;
  waypoint) TARE_LAUNCH=tare_planner_lio_launch.py ;;
  *) echo "LOCAL_PLANNER 必须为 scan 或 waypoint" >&2; exit 1 ;;
esac
# 轻量雷达：5760 点/帧，保留 10 Hz；设为 360 / 50 可恢复原始密度。
LIDAR_HORIZONTAL_SAMPLES=${LIDAR_HORIZONTAL_SAMPLES:-180}
LIDAR_VERTICAL_SAMPLES=${LIDAR_VERTICAL_SAMPLES:-32}
# GAZEBO_GUI=false ./scripts/2dslam/exploration_tare_mid360_sim.sh 可仅保留 RViz。
GAZEBO_GUI=${GAZEBO_GUI:-true}
if [[ ! $LIDAR_HORIZONTAL_SAMPLES =~ ^[1-9][0-9]*$ ||
      ! $LIDAR_VERTICAL_SAMPLES =~ ^[1-9][0-9]*$ ||
      ! $GAZEBO_GUI =~ ^(true|false)$ ]]; then
  echo "雷达采样数必须为正整数，GAZEBO_GUI 必须为 true 或 false" >&2
  exit 1
fi
export LIBGL_ALWAYS_SOFTWARE=0
# export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 清理
killall -9 gzserver gzclient fastlio_mapping lio_interface_node \
  tare_planner_node sensor_scan_generation_node waypoint_follower \
  scan_planner_node closed_loop_controller_car closed_loop_controller 2>/dev/null
sleep 2
tmux kill-session -t "$SESS" 2>/dev/null

W() { tmux new-window -t "$SESS" -n "$1" \
  "bash -c 'cd $WS && source install/setup.bash && $2; exec bash'"; }

# ============== Gazebo ==============
tmux new-session -d -s "$SESS" -n "Gazebo" \
  "bash -c 'cd $WS && source install/setup.bash && ros2 launch get_urdf get_urdf_launch.py rviz:=false gui:=$GAZEBO_GUI lidar_horizontal_samples:=$LIDAR_HORIZONTAL_SAMPLES lidar_vertical_samples:=$LIDAR_VERTICAL_SAMPLES; exec bash'"
sleep 10

# ============== Fast lio ==============
W "FAST-LIO" "ros2 launch fast_lio_robosense mapping.launch.py"

# ============== lio interface ==============
W "lio_if"    "ros2 launch lio_interface lio_interface_launch.py"

# ============== sensor scan ==============
W "sensor"    "ros2 launch sensor_scan_generation sensor_scan_generation_launch.py"

# ============== SCAN 局部规划与小车控制 ==============
if [[ $LOCAL_PLANNER == scan ]]; then
  W "Scan-Planner" "ros2 launch scan_planner scan_planner_car_lio_launch.py"
fi

# ============== tare planner ==============
sleep 3
W "TARE"      "ros2 launch tare_planner $TARE_LAUNCH"

# ============== tare 可视化 ==============
W "RViz"     "rviz2 -d $WS/src/planning/exploration/tare_planner/src/tare_planner/rviz/tare_planner_ground.rviz"

echo "========================================="
echo " Gazebo + FAST-LIO + TARE 自主探索"
echo " 局部控制: $LOCAL_PLANNER"
echo " 15 秒后自动触发探索"
echo " attach: docker exec -it lio_nav2 tmux attach -t $SESS"
echo "========================================="
