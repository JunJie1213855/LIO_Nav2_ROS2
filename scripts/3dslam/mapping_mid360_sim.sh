#!/usr/bin/env bash
# ============================================================
# MID360 三维建图/探索完整链路
#   livox_ros_driver2 (MID360 硬件驱动)
#     -> FAST-LIO -> lio_interface -> sensor_scan_generation
#     -> TARE Planner 负责前沿探索，产出探索目标 /way_point
#     -> FAR Planner 负责全局可见图规划，产出下一全局路点 /way_point
#     -> tare_scan_goal_bridge -> /tare_scan/goal
#     -> SCAN-Planner 负责局部轨迹 + closed_loop_controller_car -> /cmd_vel
#
# 坐标/TF：
#   gld_robot_description 提供 base_footprint -> chassis -> livox_frame
#   sensor_scan_generation 提供 odom -> base_footprint + /odom
#   FAR、TARE、SCAN 统一使用 odom 帧（FAR 通过 world_frame:=odom 覆盖 YAML），无需 map→odom 静态 TF
#   本脚本不启动 Gazebo（无硬件时可用 sim:=true 切换为 Gazebo 输入做联调）。
#
# 用法：
#   bash scripts/3dslam/mapping_mid360_sim.sh
#   bash scripts/3dslam/mapping_mid360_sim.sh rviz:=false
#   bash scripts/3dslam/mapping_mid360_sim.sh sim:=true gazebo_gui:=false rviz:=false
#   bash scripts/3dslam/mapping_mid360_sim.sh --dry-run
#   bash scripts/3dslam/mapping_mid360_sim.sh --stop
#
# 参数：
#   sim:=false|true      默认 false：使用 livox_ros_driver2 硬件驱动；true：Gazebo + get_urdf
#   gazebo_gui:=false|true  仅 sim:=true 生效，默认 false
#   rviz:=true|false     默认 true
#   --dry-run            只打印将要执行的命令，不启动/不清理
#   --stop               调用 helper/kill_all.sh
#
# 实机前置：
#   1) MID360 已连接；livox_ros_driver2 的 MID360_config.json 中 host/device IP 已按实际网络配置
#   2) gld_robot_description 的 URDF 已按实机安装外参标定（至少 base_footprint/chassis/livox_frame）
#   3) 可用 TARE_CONFIG / FAR_CONFIG 环境变量覆盖默认 YAML
# 默认使用 Fast-LIO；FAR 自带 VFH 局部控制器不启动，/cmd_vel 只由 SCAN 控制器发布。
# ============================================================
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SESSION="${SESSION:-mid360_3d}"

SIM=false
GAZEBO_GUI=false
RVIZ=true
DRY_RUN=false
for arg in "$@"; do
  case "$arg" in
    sim:=*) SIM="${arg#sim:=}" ;;
    gazebo_gui:=*) GAZEBO_GUI="${arg#gazebo_gui:=}" ;;
    rviz:=*) RVIZ="${arg#rviz:=}" ;;
    --dry-run) DRY_RUN=true ;;
    --stop) exec bash "$SCRIPT_DIR/../helper/kill_all.sh" ;;
    -h|--help) sed -n '2,/^# ====/p' "${BASH_SOURCE[0]}" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Unknown argument: $arg" >&2; exit 2 ;;
  esac
done
[[ "$SIM" =~ ^(true|false)$ && "$GAZEBO_GUI" =~ ^(true|false)$ && "$RVIZ" =~ ^(true|false)$ ]] || {
  echo "sim/gazebo_gui/rviz must be true or false" >&2; exit 2;
}

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

if [[ "$SIM" == true ]]; then
  USE_SIM_TIME=true
else
  USE_SIM_TIME=false
fi
TARE_SHARE="$(ros2 pkg prefix --share tare_planner)"
FAR_SHARE="$(ros2 pkg prefix --share far_planner)"
TARE_CONFIG="${TARE_CONFIG:-$TARE_SHARE/gazebo_indoor.yaml}"
FAR_CONFIG="${FAR_CONFIG:-$FAR_SHARE/config/lio_sim.yaml}"
TARE_RVIZ="$TARE_SHARE/tare_planner_ground.rviz"
[[ -f "$TARE_CONFIG" ]] || { echo "TARE config not found: $TARE_CONFIG" >&2; exit 2; }
[[ -f "$FAR_CONFIG" ]] || { echo "FAR config not found: $FAR_CONFIG" >&2; exit 2; }
[[ "$RVIZ" != true || -f "$TARE_RVIZ" ]] || { echo "TARE RViz config not found: $TARE_RVIZ" >&2; exit 2; }
STARTUP_TIMEOUT="${STARTUP_TIMEOUT:-90}"

if [[ "$DRY_RUN" != true ]]; then
  tmux kill-session -t "$SESSION" 2>/dev/null || true
  killall -9 fastlio_mapping lio_interface_node sensor_scan_generation_node \
    tare_planner_node tare_scan_goal_bridge.py far_planner terrain_cloud_generator.py \
    scan_planner_node closed_loop_controller_car livox_ros_driver2_node \
    robot_state_publisher 2>/dev/null || true
  if [[ "$SIM" == true ]]; then
    killall -9 gzserver gzclient 2>/dev/null || true
  fi
fi

FIRST=true
new_win() { # new_win <window name> <command> [args...]
  local label="$1" command runner
  shift
  printf -v command '%q ' "$@"
  if [[ "$DRY_RUN" == true ]]; then
    printf '[%s] %s\n' "$label" "$command"
    return
  fi
  printf -v runner 'cd %q && source /opt/ros/humble/setup.bash && source %q && %s; exec bash' \
    "$WS" "$WS/install/setup.bash" "$command"
  local env_args=(env "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}")
  [[ -z "${CYCLONEDDS_URI:-}" ]] || env_args+=("CYCLONEDDS_URI=$CYCLONEDDS_URI")
  if [[ "$FIRST" == true ]]; then
    tmux new-session -d -s "$SESSION" -n "$label" "${env_args[@]}" bash -lc "$runner"
    FIRST=false
  else
    tmux new-window -t "$SESSION:" -n "$label" "${env_args[@]}" bash -lc "$runner"
  fi
}

wait_for_message() { # wait_for_message <topic> <type> [timeout_s]
  local topic="$1" type="$2" limit="${3:-$STARTUP_TIMEOUT}"
  if [[ "$DRY_RUN" == true ]]; then
    printf '[wait] %s (%s, up to %ss)\n' "$topic" "$type" "$limit"
    return 0
  fi
  echo "等待 $topic 数据 (最长 ${limit}s)..."
  if ! timeout "$limit" ros2 topic echo "$topic" "$type" --once \
      --qos-reliability best_effort >/dev/null 2>&1; then
    echo "错误: 等待 $topic 超时；请查看 tmux 窗口中 FAST-LIO/lio_interface/sensor_scan 日志" >&2
    exit 1
  fi
}

# ============== 1) 输入：硬件驱动 / 可选 Gazebo 仿真 ==============
if [[ "$SIM" == true ]]; then
  new_win "Gazebo" ros2 launch get_urdf get_urdf_launch.py gui:="$GAZEBO_GUI" rviz:=false
else
  # 实机 TF：gld_robot_description（base_footprint -> chassis -> livox_frame）
  new_win "RobotTF" ros2 launch gld_robot_description gld_robot_description_launch.py rviz:=false
  # 硬件驱动：fast_lio_msg_MID360_launch.py 使用 PointCloud2 (xfer_format=0)，与 FAST-LIO mid360.yaml 匹配
  new_win "Driver" ros2 launch livox_ros_driver2 fast_lio_msg_MID360_launch.py
fi

# ============== 2) LIO：FAST-LIO + 标准位姿/点云桥接 ==============
new_win "FAST-LIO" ros2 launch fast_lio_robosense mapping.launch.py \
  use_sim_time:="$USE_SIM_TIME" rviz:=false

new_win "lio_interface" ros2 launch lio_interface lio_interface_launch.py \
  lio_type:=fastlio use_sim_time:="$USE_SIM_TIME"

# sensor_scan_generation_launch.py 把 use_sim_time 写死为 true；实机需直接运行节点传 false。
new_win "sensor_scan" ros2 run sensor_scan_generation sensor_scan_generation_node \
  --ros-args -p use_sim_time:="$USE_SIM_TIME"

# 先等 LIO 完整链路产出 /odom，再启动规划和控制器。
# 这既避免 TARE 在时钟/地图尚未就绪时初始化失败，也保证 SCAN 首次规划有有效里程计。
wait_for_message /odom nav_msgs/msg/Odometry

# ============== 3) TARE：前沿自主探索，产出探索目标 ==============
# 仅启动 TARE 规划节点；不启动其内置 waypoint_follower 或 tare_scan_goal_bridge，
# 因为本流程用 FAR 做全局规划，目标由 FAR 的路点交给 SCAN。
new_win "TARE" ros2 run tare_planner tare_planner_node --ros-args \
  --params-file "$TARE_CONFIG" -p use_sim_time:="$USE_SIM_TIME" \
  -r /way_point:=/tare_waypoint

# ============== 4) FAR：全局可见图规划 ==============
# 输入：/odom, /registered_scan, TARE 的 /tare_waypoint (作为 FAR 的 /goal_point)
# 输出：/way_point (FAR 下一全局路点)
# 不启动 far_planner_lio.launch.py 里的 far_local_planner(VFH)，避免与 SCAN 抢 /cmd_vel。
new_win "Terrain" ros2 run nav2_planner_bringup terrain_cloud_generator.py \
  --ros-args -p use_sim_time:="$USE_SIM_TIME"

new_win "FAR" ros2 run far_planner far_planner --ros-args \
  -r __node:=far_planner --params-file "$FAR_CONFIG" -p use_sim_time:="$USE_SIM_TIME" \
  -p world_frame:=odom \
  -r /odom_world:=/odom \
  -r /terrain_cloud:=/terrain_map \
  -r /terrain_local_cloud:=/registered_scan \
  -r /scan_cloud:=/registered_scan \
  -r /goal_point:=/tare_waypoint

# ============== 5) FAR /way_point -> SCAN /tare_scan/goal ==============
# 复用已有的 TARE→SCAN 目标桥接器：它订阅 /way_point，将世界/地图系目标转 odom 后发布 PoseStamped。
# FAR waypoint 现在也是 odom 帧，桥接器无需 TF 变换，直接转成 PoseStamped 并限频。
new_win "GoalBridge" ros2 run tare_planner tare_scan_goal_bridge.py --ros-args \
  -p use_sim_time:="$USE_SIM_TIME" -p planning_frame:=odom -p goal_height:=0.25 \
  -r scan_goal:=/tare_scan/goal

# ============== 6) SCAN-Planner：局部避障规划 + 差速小车控制 ==============
new_win "SCAN" ros2 launch scan_planner scan_planner_car_lio_launch.py \
  use_sim_time:="$USE_SIM_TIME" goal_topic:=/tare_scan/goal \
  body_pose_topic:=/odom sensor_pose_topic:=/odom cloud_topic:=/registered_scan

# ============== 7) 可视化 ==============
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 run rviz2 rviz2 -d "$TARE_RVIZ"
fi

if [[ "$DRY_RUN" != true ]]; then
  echo "已在 tmux 会话 '$SESSION' 中启动 MID360 完整流程 $( [[ "$SIM" == true ]] && echo '(Gazebo 输入)' || echo '(livox_ros_driver2 硬件驱动)' )"
  echo "链路: driver/Gazebo -> FAST-LIO -> lio_interface -> sensor_scan_generation"
  echo "      -> TARE (/way_point=/tare_waypoint) -> FAR (/goal_point=/tare_waypoint)"
  echo "      -> /way_point -> goal bridge -> /tare_scan/goal -> SCAN-Planner -> /cmd_vel"
  echo "查看窗口: tmux attach -t $SESSION   (Ctrl-b n/p 切换，Ctrl-b d 脱离)"
  echo "停止: bash scripts/3dslam/mapping_mid360_sim.sh --stop  或  bash scripts/helper/kill_all.sh"
fi
