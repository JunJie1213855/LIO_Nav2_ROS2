#!/usr/bin/env bash
# ============================================================
# RF2O 在线建图 — 2D LiDAR（单线激光雷达）直接二维建图，Gazebo + RF2O + slam_toolbox + Nav2
# 传感器标识 2dlidar：直接消费二维 LaserScan；可选 HGVD 探索与 Nav2 移动执行。
# 本脚本只编排 tmux 窗口，各节点由其所属功能包的 launch 启动。
# 数据流：
#   Gazebo /scan_raw -> RF2O -> /odom + odom -> base_footprint TF
#   /scan_raw -> ScanTF（等待扫描时刻的 TF）-> /scan -> slam_toolbox
#   slam_toolbox -> /map + map -> odom TF -> Nav2 -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> Gazebo
# 启动：bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh
# 日志：tmux attach -t mapping_rf2o（Ctrl-b n/p 切换，Ctrl-b d 脱离）
# 停止：bash scripts/helper/kill_all.sh
# 参数：world:=office_cpr（外部数据集世界）或 world_path:=绝对路径；gazebo_gui/rviz:=true/false
# ============================================================
set -e

# ================ 工作空间与运行参数 ================
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESSION=mapping_rf2o
if [[ "${1:-}" == "--stop" ]]; then
  exec bash "$SCRIPT_DIR/../helper/kill_all.sh"
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
# WORLD="$(ros2 pkg prefix --share get_urdf)/worlds/house.world"
WORLD=
BRINGUP="$(ros2 pkg prefix --share nav2_planner_bringup)"
SIM_WORLD=office_cpr
SPAWN_X=0.0
SPAWN_Y=0.0
SPAWN_Z=0.10
SPAWN_YAW=0.0
HGVD=true
HGVD_PARAMS=
# 无可用探索点时返回本次记录的 home。
RETURN_TO_START=true
NAVIGATION_ENABLED=true
RVIZ=true
GUI=false
TOLERANCE=0.05
DRY_RUN=false
for arg in "$@"; do
  case "$arg" in
    world_path:=*) WORLD="${arg#world_path:=}"; SIM_WORLD="$WORLD" ;;
    world:=*) SIM_WORLD="${arg#world:=}" ;;
    spawn_x:=*) SPAWN_X="${arg#spawn_x:=}" ;;
    spawn_y:=*) SPAWN_Y="${arg#spawn_y:=}" ;;
    spawn_z:=*) SPAWN_Z="${arg#spawn_z:=}" ;;
    spawn_yaw:=*) SPAWN_YAW="${arg#spawn_yaw:=}" ;;
    rviz:=*) RVIZ="${arg#rviz:=}" ;;
    gazebo_gui:=*) GUI="${arg#gazebo_gui:=}" ;;
    goal_xy_tolerance:=*) TOLERANCE="${arg#goal_xy_tolerance:=}" ;;
    hgvd:=*) HGVD="${arg#hgvd:=}" ;;
    hgvd_params_file:=*) HGVD_PARAMS="${arg#hgvd_params_file:=}" ;;
    return_to_start:=*) RETURN_TO_START="${arg#return_to_start:=}" ;;
    navigation_enabled:=*) NAVIGATION_ENABLED="${arg#navigation_enabled:=}" ;;
    --dry-run) DRY_RUN=true ;;
    *) echo "Unknown argument: $arg"; exit 2 ;;
  esac
done
[[ -z "$WORLD" || -f "$WORLD" ]] || { echo "World does not exist: $WORLD"; exit 2; }
[[ "$RVIZ" =~ ^(true|false)$ && "$GUI" =~ ^(true|false)$ ]] || { echo "rviz/gazebo_gui must be true or false"; exit 2; }
[[ "$HGVD" =~ ^(true|false)$ && "$RETURN_TO_START" =~ ^(true|false)$ && "$NAVIGATION_ENABLED" =~ ^(true|false)$ ]] || {
  echo "hgvd/return_to_start/navigation_enabled must be true or false"; exit 2;
}
RVIZ_CONFIG="$BRINGUP/rviz/nav2_rf2o.rviz"
if [[ "$HGVD" == true ]]; then
  HGVD_SHARE="$(ros2 pkg prefix --share hgvd_exploration)"
  HGVD_PARAMS="${HGVD_PARAMS:-$HGVD_SHARE/config/hgvd_lio_sim.yaml}"
  [[ -f "$HGVD_PARAMS" ]] || { echo "HGVD parameters not found: $HGVD_PARAMS"; exit 2; }
  RVIZ_CONFIG="$BRINGUP/rviz/rf2o_hgvd.rviz"
fi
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
# 以下窗口并发运行；启动顺序不代表下游节点已经就绪。

# ================ Gazebo 仿真与单线雷达（发布 /scan_raw、/clock）================
# new_win "Gazebo" ros2 launch get_urdf get_urdf_launch.py \
#   robot:=diff_robot_2d_laser_odom "world_path:=$WORLD" "gui:=$GUI" rviz:=false
new_win "Gazebo" ros2 launch get_urdf gazebo_worlds_launch.py \
  "world:=$SIM_WORLD" "gui:=$GUI" rviz:=false \
  "spawn_x:=$SPAWN_X" "spawn_y:=$SPAWN_Y" "spawn_z:=$SPAWN_Z" "spawn_yaw:=$SPAWN_YAW"


# ================ RF2O 激光里程计（/scan_raw -> /odom + odom→base_footprint TF）================
# 算法包 rf2o_laser_odometry；该 launch 创建 rf2o_laser_odometry_node。
# 算法节点入口：src/localization/lio/RF2O/src/CLaserOdometry2DNode.cpp。
# publish_tf:=true：本节点独占 odom→base_footprint 动态 TF 发布权。
new_win "RF2O" ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  laser_scan_topic:=/scan_raw odom_topic:=/odom base_frame_id:=base_footprint \
  odom_frame_id:=odom publish_tf:=true use_sim_time:=true

# ================ 扫描中间层 ScanTF（原时间戳 /scan_raw -> /scan）================
new_win "ScanTF" ros2 launch scan_tf_gate scan_tf_gate.launch.py use_sim_time:=true

# ============== RViz 可视化 slam_toolbox 建图过程 ==============
if [[ "$RVIZ" == true ]]; then
  new_win "rviz-slam" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py     "rviz_config:=$BRINGUP/rviz/nav2.rviz" rviz_name:=rviz2_slam use_sim_time:=true
fi

# ================ slam_toolbox 2D SLAM（在线建图 + map→odom TF）================
new_win "SLAM" ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true "slam_params_file:=$BRINGUP/config/slam_toolbox_2d_params.yaml"

# ================ Nav2 + 速度平滑（/cmd_vel_nav -> 限加速度 -> /cmd_vel）================
new_win "Nav2" ros2 launch nav2_planner_bringup nav2_online_launch.py \
  use_sim_time:=true "params_file:=$BRINGUP/config/nav2_2d_exploration_params.yaml" \
  "goal_xy_tolerance:=$TOLERANCE"

# ================ HGVD Explorer（在线地图 -> 探索目标 -> Nav2）================
# hgvd_exploration/explore.launch.py 创建 hgvd_explorer；参数由 HGVD 包自己的 YAML 管理。
# 输入 /map 和 map→base_footprint TF；向 navigate_to_pose 派发目标，不直接发布 /cmd_vel。
# 等地图、TF、Nav2 就绪后自动探索；navigation_enabled:=false 可只预览拓扑。
if [[ "$HGVD" == true ]]; then
  new_win "HGVD" ros2 launch hgvd_exploration explore.launch.py     "params_file:=$HGVD_PARAMS" use_sim_time:=true robot_base_frame:=base_footprint     "navigation_enabled:=$NAVIGATION_ENABLED" "return_to_start:=$RETURN_TO_START"     visualize:=true rviz:=false
fi

# ================ RViz 可视化与目标交互（地图、激光、路径、Nav2 Goal）================
# rf2o_nav2_rviz.launch.py 仅创建 rviz2，加载 nav2_rf2o.rviz，不运行 SLAM 算法。
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py use_sim_time:=true "rviz_config:=$RVIZ_CONFIG"
fi

# ================ 启动完成：查看日志与统一停止命令 ================
if [[ "$DRY_RUN" == false ]]; then
  echo "Started $SESSION: Gazebo | RF2O | ScanTF | SLAM | Nav2 | HGVD | RViz"
  [[ "$HGVD" == false ]] || echo "HGVD: autonomous exploration enabled=$NAVIGATION_ENABLED"
  echo "View logs: tmux attach -t $SESSION"
  echo "Stop: bash scripts/helper/kill_all.sh"
fi
