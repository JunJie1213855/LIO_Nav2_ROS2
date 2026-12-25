#!/usr/bin/env bash
# ============================================================
# MID360 3D LiDAR 仿真 — FAST-LIO 里程计 + Cartographer 2D：三维点云高度切片并压平为 2D PointCloud2
#
# 修正点：Cartographer 不再订阅 /scan (LaserScan)，而是订阅 /cloud_2d (PointCloud2)。
# 数据流：
#   Gazebo(simple_car, MID360) -> /livox/lidar (PointCloud2) + /livox/imu
#   FAST-LIO -> /cloud_registered + /Odometry
#   lio_interface -> /registered_scan (odom 系点云) + /registered_odometry
#   sensor_scan_generation -> /lidar_frame_pcd (livox_frame 系点云) + /odom + TF odom->base_footprint
#   pointcloud_to_cloud2d: /livox/lidar -> 高度切片 [0.3,2.0] m 内点保留、z 置 0 -> /cloud_2d (PointCloud2)
#   Cartographer 2D: points2 remap -> /cloud_2d (num_point_clouds=1, num_laser_scans=0)
#                    imu remap -> /livox/imu, odom remap -> /odom (use_odometry=true)
#   旧 pointcloud_to_laserscan -> /scan 仅保留给 RViz 显示，不是 Cartographer 输入。
#
# 用法：
#   bash scripts/2dslam/mapping_carto_mid360_sim.sh
#   bash scripts/2dslam/mapping_carto_mid360_sim.sh gazebo_gui:=false rviz:=false teleop:=false   # 无头调试
#   bash scripts/2dslam/mapping_carto_mid360_sim.sh --stop                                       # 调用 kill_all.sh
# 查看日志：tmux attach -t mapping_carto
# ============================================================
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESSION=mapping_carto
if [[ "${1:-}" == "--stop" ]]; then
  exec bash "$SCRIPT_DIR/../helper/kill_all.sh"
fi

GAZEBO_GUI=true
RVIZ=true
TELEOP=true
for arg in "$@"; do
  case "$arg" in
    gazebo_gui:=*) GAZEBO_GUI="${arg#gazebo_gui:=}" ;;
    rviz:=*) RVIZ="${arg#rviz:=}" ;;
    teleop:=*) TELEOP="${arg#teleop:=}" ;;
    *) echo "Unknown argument: $arg"; exit 2 ;;
  esac
done
[[ "$GAZEBO_GUI" =~ ^(true|false)$ && "$RVIZ" =~ ^(true|false)$ && "$TELEOP" =~ ^(true|false)$ ]] || {
  echo "gazebo_gui/rviz/teleop must be true or false"; exit 2;
}

source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

tmux kill-session -t "$SESSION" 2>/dev/null || true
killall -9 gzserver gzclient 2>/dev/null || true

FIRST=true
new_win() { # new_win <window name> <command string>
  local label="$1" command="$2" runner
  printf -v runner 'cd %q && source /opt/ros/humble/setup.bash && source %q && { %s; } 2>&1 | tee %q; exec bash' \
    "$WORKSPACE_ROOT" "$WORKSPACE_ROOT/install/setup.bash" "$command" "/tmp/carto_mid360_${SESSION}_${label}.log"
  local env_args=(env "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" PYTHONUNBUFFERED=1)
  [[ -z "${CYCLONEDDS_URI:-}" ]] || env_args+=("CYCLONEDDS_URI=$CYCLONEDDS_URI")
  if [[ "$FIRST" == true ]]; then
    tmux new-session -d -s "$SESSION" -n "$label" "${env_args[@]}" bash -lc "$runner"
    FIRST=false
  else
    tmux new-window -t "$SESSION:" -n "$label" "${env_args[@]}" bash -lc "$runner"
  fi
}

if [[ "$TELEOP" == true ]]; then
  new_win "GUI控制" "ros2 run gui_teleop gui_teleop_node"
fi

# ============== FAST-LIO 里程计（仿真时间）================
new_win "FAST-LIO" "ros2 launch fast_lio_robosense mapping.launch.py use_sim_time:=true rviz:=false"

# 里程计接口 (odom TF 桥接；需要 robot_state_publisher 的 base_footprint→livox_frame)
new_win "lio_interface" "ros2 launch lio_interface lio_interface_launch.py use_sim_time:=true"

# ============== Gazebo 仿真（simple_car + MID360）================
new_win "Gazebo" "ros2 launch get_urdf get_urdf_launch.py gui:=$GAZEBO_GUI rviz:=$RVIZ"

# ============== 点云组装 + 里程计发布 ==============
new_win "sensor_scan" "ros2 launch sensor_scan_generation sensor_scan_generation_launch.py"

# ============== 3D MID360 点云 -> 压缩到 2D 的 PointCloud2 ==============
# 直接使用 Gazebo 发布的原始 /livox/lidar（frame livox_frame，约 3490 点/帧，未经过 FAST-LIO 体素降采样）。
# 保留高度 0.3~2.0 m 内的点、z 置 0、保留 intensity，输出 /cloud_2d（约 2070 点/帧）。
# 注意：不要用 sensor_scan_generation 的 /lidar_frame_pcd（它是降采样配准云，约 520 点/帧，仅 240 点通过切片）。
new_win "Cloud2D" "ros2 launch cartographer_bag_tools pointcloud_to_cloud2d_launch.py input_topic:=/livox/lidar output_topic:=/cloud_2d use_sim_time:=true"

# ============== 旧 LaserScan (/scan) — 仅供 RViz 显示，不送入 Cartographer ==============
if [[ "$RVIZ" == true ]]; then
  new_win "pc2laser" "ros2 launch nav2_planner_bringup pointcloud_to_laserscan_launch.py"
fi

# ============== Cartographer 2D：points2 -> /cloud_2d (PointCloud2) + /livox/imu + /odom ==============
new_win "Cartographer" "ros2 launch cartographer_bag_tools cartographer_mid360_full_launch.py use_sim_time:=true rviz:=false"

echo "已在 tmux 会话 '$SESSION' 中启动 MID360 Cartographer 建图。"
echo "Cartographer 输入：/cloud_2d (PointCloud2, z=0) + /livox/imu + /odom；/scan LaserScan 仅供 RViz。"
echo "查看输出: tmux attach -t $SESSION   (Ctrl-b n/p 切换窗口, Ctrl-b d 退出)"
echo "停止: bash scripts/2dslam/mapping_carto_mid360_sim.sh --stop"
echo "保存地图可参考 docs/cartographer_carto_sim.md 中的 /finish_trajectory + /write_state 流程。"
