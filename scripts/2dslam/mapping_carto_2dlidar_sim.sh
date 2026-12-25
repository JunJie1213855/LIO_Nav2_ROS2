#!/usr/bin/env bash
# ============================================================
# Cartographer 2D 建图 — 2D LiDAR（单线激光雷达）直接二维建图，Gazebo 仿真
# 传感器标识 2dlidar：Cartographer 直接消费二维 LaserScan（/scan_raw）；本脚本不做 3D→2D 投影。
# 需要三维 MID360 点云切层投影二维建图时，请用 mapping_carto_mid360_sim.sh / mapping_carto_mid360_sim_single.sh。
# 可选 HGVD 探索与 Nav2 移动执行。
# 对应 mapping_rf2o_2dlidar_sim.sh 的 Cartographer 版本；本脚本只编排 tmux 窗口，各节点由所属功能包 launch 启动。
# 数据流（不再需要 RF2O / slam_toolbox / 回波适配器）：
#   Gazebo /scan_raw (LaserScan, frame laser) ─────────────────► cartographer_node
#   Gazebo /imu (Imu) ──────────────────────────────────────────► cartographer_node
#   Gazebo diff_drive /odom_sim (Odometry 先验) ───────────────► cartographer_node (remap odom)
#   cartographer_node -> TF map→odom→base_footprint + /submap_list + /scan_matched_points2
#   cartographer_occupancy_grid_node -> /map (OccupancyGrid，Cartographer 原始概率值：空闲如 33、未知 -1)
#   occupancy_grid_threshold_node -> /map_hgvd（仅供 HGVD：<65 的空闲概率归一为 0，>=65 为 100，未知 -1）
#   tf_to_odom.py -> 从 odom→base_footprint TF 发布 /odom（Nav2 所需 Odometry）
#   /scan_raw -> ScanTF（等 odom→laser TF）-> /scan（只给 Nav2 代价地图/RViz/HGVD，不喂给 Cartographer）
#   Cartographer /map + TF -> Nav2 -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> Gazebo
#   Cartographer /map -> 阈值归一化 /map_hgvd + TF -> HGVD Explorer -> Nav2 navigate_to_pose（可选自主探索）
# 启动：bash scripts/2dslam/mapping_carto_2dlidar_sim.sh
# 日志：tmux attach -t mapping_carto_sim（Ctrl-b n/p 切换，Ctrl-b d 脱离）
# 停止：bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop（与 mapping_rf2o_2dlidar_sim.sh 相同，调用 kill_all.sh）
# 参数：world:=office_cpr（外部数据集世界）或 world_path:=绝对路径；
#       gazebo_gui:=false rviz:=false hgvd:=false navigation_enabled:=false 等
#       （与 mapping_rf2o_2dlidar_sim.sh 相同的参数集合）
# ============================================================
set -e

# ================ 工作空间与运行参数 ================
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESSION=mapping_carto_sim
if [[ "${1:-}" == "--stop" ]]; then
  exec bash "$SCRIPT_DIR/../helper/kill_all.sh"
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
WORLD=
BRINGUP="$(ros2 pkg prefix --share nav2_planner_bringup)"
BAG_TOOLS_SHARE="$(ros2 pkg prefix --share cartographer_bag_tools)"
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
# Cartographer 专用建图视图：/map + /scan_matched_points2 + RobotModel + TF。
RVIZ_SLAM_CONFIG="$BAG_TOOLS_SHARE/rviz/cartographer_bag_carto.rviz"
if [[ "$HGVD" == true ]]; then
  HGVD_SHARE="$(ros2 pkg prefix --share hgvd_exploration)"
  HGVD_PARAMS="${HGVD_PARAMS:-$HGVD_SHARE/config/hgvd_lio_sim.yaml}"
  [[ -f "$HGVD_PARAMS" ]] || { echo "HGVD parameters not found: $HGVD_PARAMS"; exit 2; }
  RVIZ_CONFIG="$BRINGUP/rviz/rf2o_hgvd.rviz"
fi
[[ -f "$BAG_TOOLS_SHARE/config/cartographer_sim_2d.lua" && -f "$BAG_TOOLS_SHARE/launch/cartographer_sim_launch.py" ]] || {
  echo "Missing cartographer_sim config/launch. Rebuild cartographer_bag_tools first."; exit 2;
}
[[ -f "$RVIZ_SLAM_CONFIG" ]] || { echo "Missing Cartographer RViz config: $RVIZ_SLAM_CONFIG"; exit 2; }
command -v tmux >/dev/null
if [[ "$DRY_RUN" == false ]] && tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo "Session $SESSION is already running. Stop with: bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop"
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
  printf -v runner 'cd %q && source /opt/ros/humble/setup.bash && source %q && %s; exec bash' \
    "$WS" "$WS/install/setup.bash" "$command"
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

# ================ Gazebo 仿真与机器人（发布 /scan_raw、/imu、/odom_sim、/clock、TF）================
new_win "Gazebo" ros2 launch get_urdf gazebo_worlds_launch.py \
  "world:=$SIM_WORLD" "gui:=$GUI" rviz:=false \
  "spawn_x:=$SPAWN_X" "spawn_y:=$SPAWN_Y" "spawn_z:=$SPAWN_Z" "spawn_yaw:=$SPAWN_YAW"

# ================ Cartographer 2D 建图（+ occupancy grid + /odom 桥接）================
# cartographer_node：直接订阅 /scan_raw + /imu，用 /odom_sim 做轮速先验，自己发布 map→odom→base_footprint。
# 配置：cartographer_bag_tools/config/cartographer_sim_2d.lua（无 RF2O、无 slam_toolbox）。
# cartographer_occupancy_grid_node：/map (OccupancyGrid，Cartographer 概率占用值)。
# occupancy_grid_threshold_node：/map -> /map_hgvd。HGVD 源码只把数值0当空闲，
#   而 Cartographer 的空闲格概率为33等；适配节点把<65的空闲概率归一为0、>=65归一为100、
#   未知-1，供 HGVD 的 map_topic 使用，不改 HGVD 算法；Nav2/RViz 仍用原始 /map。
# nav2_planner_bringup/tf_to_odom.py：从 odom→base_footprint TF 生成 /odom 给 Nav2。
new_win "Cartographer" ros2 launch cartographer_bag_tools cartographer_sim_launch.py use_sim_time:=true

# ================ 扫描中间层 ScanTF（原时间戳 /scan_raw -> /scan，仅供 Nav2/RViz/HGVD）================
# 注意：Cartographer 本身直接消费 /scan_raw，不经过 ScanTF；ScanTF 等待 Cartographer 发出的
# odom→laser TF 后再输出 /scan，避免循环依赖。Nav2 的 local/global costmap 观测仍订阅 /scan。
new_win "ScanTF" ros2 launch scan_tf_gate scan_tf_gate.launch.py use_sim_time:=true

# ============== RViz 可视化 Cartographer 建图过程（/map、/scan_matched_points2、TF）==============
if [[ "$RVIZ" == true ]]; then
  new_win "rviz-slam" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py \
    "rviz_config:=$RVIZ_SLAM_CONFIG" rviz_name:=rviz2_slam use_sim_time:=true
fi

# ================ Nav2 + 速度平滑（/cmd_vel_nav -> 限加速度 -> /cmd_vel）================
new_win "Nav2" ros2 launch nav2_planner_bringup nav2_online_launch.py \
  use_sim_time:=true "params_file:=$BRINGUP/config/nav2_2d_exploration_params.yaml" \
  "goal_xy_tolerance:=$TOLERANCE"

# ================ HGVD Explorer（在线地图 -> 探索目标 -> Nav2）================
# 输入 /map 和 map→base_footprint TF；向 navigate_to_pose 派发目标，不直接发布 /cmd_vel。
if [[ "$HGVD" == true ]]; then
  new_win "HGVD" ros2 launch hgvd_exploration explore.launch.py \
    "params_file:=$HGVD_PARAMS" use_sim_time:=true robot_base_frame:=base_footprint \
    map_topic:=/map_hgvd \
    "navigation_enabled:=$NAVIGATION_ENABLED" "return_to_start:=$RETURN_TO_START" \
    visualize:=true rviz:=false
fi

# ================ RViz 可视化与目标交互（地图、激光、路径、Nav2 Goal / HGVD 标记）================
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py \
    use_sim_time:=true "rviz_config:=$RVIZ_CONFIG"
fi

# ================ 启动完成：查看日志与统一停止命令 ================
if [[ "$DRY_RUN" == false ]]; then
  echo "Started $SESSION: Gazebo | Cartographer | ScanTF | Nav2$([[ "$HGVD" == true ]] && echo ' | HGVD')$([[ "$RVIZ" == true ]] && echo ' | rviz-slam | RViz')"
  [[ "$HGVD" == false ]] || echo "HGVD: autonomous exploration enabled=$NAVIGATION_ENABLED"
  echo "Cartographer input: /scan_raw + /imu + /odom_sim; output: /map + map->odom->base_footprint + /odom(bridge)"
  echo "View logs: tmux attach -t $SESSION"
  echo "Stop: bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop"
fi
