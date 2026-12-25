#!/usr/bin/env bash
# ============================================================
# RF2O 已有地图导航：Gazebo -> RF2O -> AMCL 重定位 -> Nav2
# 必须传入 map:=地图.yaml；不启动 slam_toolbox 或 HGVD。
# RViz 先点 2D Pose Estimate 初始化地图中的位置，再点 Nav2 Goal。
# 停止统一用 bash scripts/helper/kill_all.sh。
# ============================================================
set -e

# ================ 工作空间与运行参数 ================
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESSION=nav_rf2o
if [[ "${1:-}" == "--stop" ]]; then
  exec bash "$SCRIPT_DIR/../helper/kill_all.sh"
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
WORLD="$(ros2 pkg prefix --share get_urdf)/worlds/map_scene_4.world"
BRINGUP="$(ros2 pkg prefix --share nav2_planner_bringup)"
MAP=
RVIZ=true
GUI=true
TOLERANCE=0.05
DRY_RUN=false
for arg in "$@"; do
  case "$arg" in
    world_path:=*) WORLD="${arg#world_path:=}" ;;
    rviz:=*) RVIZ="${arg#rviz:=}" ;;
    gazebo_gui:=*) GUI="${arg#gazebo_gui:=}" ;;
    goal_xy_tolerance:=*) TOLERANCE="${arg#goal_xy_tolerance:=}" ;;
    map:=*) MAP="${arg#map:=}" ;;
    --dry-run) DRY_RUN=true ;;
    *) echo "Unknown argument: $arg"; exit 2 ;;
  esac
done
[[ -f "$WORLD" ]] || { echo "World does not exist: $WORLD"; exit 2; }
[[ "$RVIZ" =~ ^(true|false)$ && "$GUI" =~ ^(true|false)$ ]] || { echo "rviz/gazebo_gui must be true or false"; exit 2; }
[[ -n "$MAP" && -f "$MAP" ]] || {
  echo "A saved map YAML is required: bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh map:=/absolute/map.yaml"; exit 2;
}
MAP="$(realpath "$MAP")"
RVIZ_CONFIG="$BRINGUP/rviz/nav_rf2o.rviz"
command -v tmux >/dev/null
if [[ "$DRY_RUN" == false ]] && tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo "Session $SESSION is already running. Stop with: bash scripts/helper/kill_all.sh"
  exit 1
fi
# ================ tmux 窗口编排工具（不在此实现算法）================
FIRST=true
new_win() {
  local label="$1" command runner
  shift
  printf -v command '%q ' "$@"
  if [[ "$DRY_RUN" == true ]]; then
    printf '[%s] %s\n' "$label" "$command"
    return
  fi
  printf -v runner 'cd %q && source /opt/ros/humble/setup.bash && source %q && %s; exec bash'     "$WS" "$WS/install/setup.bash" "$command"
  # 显式传入 DDS 和仿真环境，避免已有 tmux 服务保留旧环境。
  local env_args=(env "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}")
  [[ -z "${GAZEBO_MASTER_URI:-}" ]] || env_args+=("GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI")
  [[ -z "${CYCLONEDDS_URI:-}" ]] || env_args+=("CYCLONEDDS_URI=$CYCLONEDDS_URI")
  if [[ "$FIRST" == true ]]; then
    tmux new-session -d -s "$SESSION" -n "$label" "${env_args[@]}" bash -lc "$runner"
    FIRST=false
  else
    tmux new-window -t "$SESSION:" -n "$label" "${env_args[@]}" bash -lc "$runner"
  fi
}

# ================ Gazebo + 单线雷达（/scan_raw、/clock）================
new_win "Gazebo" ros2 launch get_urdf get_urdf_launch.py \
  robot:=diff_robot_2d_laser_odom "world_path:=$WORLD" "gui:=$GUI" rviz:=false

# ================ RF2O 连续里程计（/odom + odom→base_footprint）================
new_win "RF2O" ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  laser_scan_topic:=/scan_raw odom_topic:=/odom base_frame_id:=base_footprint \
  odom_frame_id:=odom publish_tf:=true use_sim_time:=true

# ================ 扫描中间层（等待扫描时刻 TF，/scan_raw -> /scan）================
new_win "ScanTF" ros2 launch scan_tf_gate scan_tf_gate.launch.py use_sim_time:=true

# ================ 已有地图 + AMCL 定位（/map + map→odom）================
# nav2_bringup 的 localization_launch.py 启动 map_server、amcl 和定位生命周期管理器。
# AMCL 订阅 /scan，通过 /initialpose 接收 RViz 初始位置；本入口不再建图。
new_win "Localization" ros2 launch nav2_bringup localization_launch.py \
  "map:=$MAP" "params_file:=$BRINGUP/config/rf2o_localization_params.yaml" \
  use_sim_time:=true autostart:=true use_composition:=False

# ================ Nav2 全局规划与局部控制（定位后接收导航目标）================
new_win "Nav2" ros2 launch nav2_planner_bringup nav2_online_launch.py \
  use_sim_time:=true "params_file:=$BRINGUP/config/nav2_2d_exploration_params.yaml" \
  "goal_xy_tolerance:=$TOLERANCE"

# ================ RViz 定位与导航（2D Pose Estimate / Nav2 Goal）================
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py \
    use_sim_time:=true "rviz_config:=$RVIZ_CONFIG"
fi
if [[ "$DRY_RUN" == false ]]; then
  echo "Started $SESSION: Gazebo | RF2O | ScanTF | Localization | Nav2 | RViz"
  echo "Initialize pose in RViz with 2D Pose Estimate, then select Nav2 Goal."
  echo "View logs: tmux attach -t $SESSION"
  echo "Stop: bash scripts/helper/kill_all.sh"
fi
