#!/usr/bin/env bash
# ============================================================
# RF2O 在线建图 — 2D LiDAR（单线激光雷达）直接二维建图，ROS2 bag 回放版
# 这条链路使用 RF2O + ScanTF + slam_toolbox，不使用 Cartographer；也不做三维点云切层投影。
# 与 mapping_rf2o_2dlidar_sim.sh 使用同一条二维建图数据流，只是把 Gazebo 换成 bag：
#   /horizontal_laser_2d (MultiEchoLaserScan)
#     -> multi_echo_to_laser_scan -> /scan_raw (LaserScan)
#   base_footprint -> horizontal_laser_link (静态 TF，等价于仿真 URDF 的激光安装)
#   /scan_raw -> RF2O -> /odom + odom -> base_footprint TF
#   /scan_raw -> scan_tf_gate（等扫描时刻的 TF）-> /scan -> slam_toolbox
#   slam_toolbox -> /map + map -> odom TF -> RViz
# 仅回放水平激光与 /clock；bag 里的 imu、vertical_laser_2d 不参与本 2D 建图链路。
# 不启动：Gazebo、robot_state_publisher、Nav2、HGVD（无需导航/探索）。
#
# 用法：
#   bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh <bag 名或绝对路径> [选项]
#   bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh b0-2014-07-11-10-58-16
#   bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh /mnt/d/dataset/SLAM/cartographer/b0-2014-07-11-10-58-16
#   bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --stop       # 只关闭本脚本的 tmux 会话
# 选项（均与 mapping_rf2o_2dlidar_sim.sh 的 key:=value 风格一致）：
#   rate:=1.0          回放倍率（>0）
#   rviz:=true         RViz 开关
#   save_map:=true     回放正常结束后自动用 map_saver_cli 保存 <run_dir>/map.{pgm,yaml}
#   echo_index:=0      MultiEchoLaserScan 中取第几个回波（默认首个）
#   delay:=8.0         回放前等待时间 [s]，让各节点完成发现（RViz 初始化较慢，留足余量）
#   start_offset:=N    从 bag 第 N 秒开始（快速预览/续跑调试用）
#   run_dir:=<path>    本次日志、地图与状态文件目录；默认 output/cartographer_bag/<bag 名>
#   --dry-run          只打印将执行的命令
# 运行：
#   tmux attach -t mapping_rf2o_bag     （Ctrl-b n/p 切换，Ctrl-b d 脱离）
#   cat <run_dir>/logs/RF2O.log         # 各节点日志
#   cat <run_dir>/playback.exit         # 0 = rosbag2 正常回放完
#   cat <run_dir>/map_saver.exit        # 0 = 地图保存成功
# ============================================================
set -e

SESSION=mapping_rf2o_bag
if [[ "${1:-}" == "--stop" ]]; then
  if tmux has-session -t "=$SESSION" 2>/dev/null; then
    tmux kill-session -t "=$SESSION"
    echo "Stopped tmux session $SESSION"
  else
    echo "Session $SESSION is not running"
  fi
  exit 0
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
set -o pipefail

# ================ 默认参数 ================
DATASET_ROOT="${DATASET_ROOT:-/mnt/d/dataset/SLAM/cartographer}"
OUTPUT_ROOT="${OUTPUT_ROOT:-$WS/output/cartographer_bag}"
BAG_ARG=""
RATE=1.0
RVIZ=true
SAVE_MAP=true
ECHO_INDEX=0
PLAY_DELAY=8.0
START_OFFSET=""
RUN_DIR=""
DRY_RUN=false
for arg in "$@"; do
  case "$arg" in
    bag:=*) BAG_ARG="${arg#bag:=}" ;;
    rate:=*) RATE="${arg#rate:=}" ;;
    rviz:=*) RVIZ="${arg#rviz:=}" ;;
    save_map:=*) SAVE_MAP="${arg#save_map:=}" ;;
    echo_index:=*) ECHO_INDEX="${arg#echo_index:=}" ;;
    delay:=*) PLAY_DELAY="${arg#delay:=}" ;;
    start_offset:=*) START_OFFSET="${arg#start_offset:=}" ;;
    run_dir:=*) RUN_DIR="${arg#run_dir:=}" ;;
    --dry-run) DRY_RUN=true ;;
    -h|--help) sed -n '2,32p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    -*) echo "Unknown argument: $arg"; exit 2 ;;
    *)
      if [[ -z "$BAG_ARG" ]]; then
        BAG_ARG="$arg"
      else
        echo "Unknown argument: $arg"; exit 2
      fi
      ;;
  esac
done

# ================ 参数与 bag 校验 ================
if [[ -z "$BAG_ARG" ]]; then
  echo "用法: bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh <bag 名或绝对路径> [rate:=1.0] [rviz:=true|false] [save_map:=true|false]"
  echo "可用数据集（$DATASET_ROOT）:"
  find "$DATASET_ROOT" -mindepth 1 -maxdepth 1 -type d -printf '  %f\n' 2>/dev/null | sort || true
  exit 2
fi
[[ "$RVIZ" =~ ^(true|false)$ && "$SAVE_MAP" =~ ^(true|false)$ ]] || {
  echo "rviz/save_map must be true or false"; exit 2; }
[[ "$RATE" =~ ^[0-9]*\.?[0-9]+$ ]] && awk -v r="$RATE" 'BEGIN { exit !(r > 0) }' || {
  echo "rate must be > 0"; exit 2; }
[[ "$PLAY_DELAY" =~ ^[0-9]*\.?[0-9]+$ ]] || { echo "delay must be >= 0"; exit 2; }
[[ "$ECHO_INDEX" =~ ^[0-9]+$ ]] || { echo "echo_index must be a non-negative integer"; exit 2; }
[[ -z "$START_OFFSET" || "$START_OFFSET" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo "start_offset must be a non-negative number"; exit 2; }

if [[ -d "$BAG_ARG" && -f "$BAG_ARG/metadata.yaml" ]]; then
  BAG_PATH="$(cd -- "$BAG_ARG" && pwd)"
elif [[ -d "$DATASET_ROOT/$BAG_ARG" && -f "$DATASET_ROOT/$BAG_ARG/metadata.yaml" ]]; then
  BAG_PATH="$(cd -- "$DATASET_ROOT/$BAG_ARG" && pwd)"
else
  echo "Bag not found: $BAG_ARG"
  echo "Available:"
  find "$DATASET_ROOT" -mindepth 1 -maxdepth 1 -type d -printf '  %f\n' 2>/dev/null | sort || true
  exit 2
fi
BAG_NAME="$(basename -- "$BAG_PATH")"
grep -Eq 'name:[[:space:]]*/?horizontal_laser_2d[[:space:]]*$' "$BAG_PATH/metadata.yaml" || {
  echo "Bag has no horizontal_laser_2d topic: $BAG_PATH"; exit 2; }

RUN_DIR="${RUN_DIR:-$OUTPUT_ROOT/$BAG_NAME}"
mkdir -p "$RUN_DIR/logs"
RUN_DIR="$(cd -- "$RUN_DIR" && pwd)"
MAP_PREFIX="$RUN_DIR/map"
HELPER="$SCRIPT_DIR/../helper/mapping_rf2o_2dlidar_bag_play_and_save.sh"
BRINGUP="$(ros2 pkg prefix --share nav2_planner_bringup)"
SLAM_PARAMS="$BRINGUP/config/slam_toolbox_2d_params.yaml"
BAG_TOOLS_SHARE="$(ros2 pkg prefix --share cartographer_bag_tools)"
RVIZ_CONFIG="$BAG_TOOLS_SHARE/rviz/cartographer_bag.rviz"
[[ -f "$SLAM_PARAMS" && -f "$RVIZ_CONFIG" && -x "$HELPER" ]] || {
  echo "Missing launch/config/helper file"; exit 2; }
command -v tmux >/dev/null
if [[ "$DRY_RUN" == false ]] && tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo "Session $SESSION is already running. Stop with: bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --stop"
  exit 1
fi

if [[ "$DRY_RUN" == false ]]; then
  # 清除上一次运行的完成标记，避免监视脚本误判；map_saver_cli 会覆盖同名地图。
  rm -f "$RUN_DIR/playback.exit" "$RUN_DIR/map_saver.exit"
  {
    echo "bag=$BAG_PATH"
    echo "rate=$RATE"
    echo "rviz=$RVIZ"
    echo "save_map=$SAVE_MAP"
    echo "echo_index=$ECHO_INDEX"
    echo "delay=$PLAY_DELAY"
    echo "start_offset=$START_OFFSET"
    echo "started=$(date -Is)"
  } > "$RUN_DIR/run_info.txt"
fi

# ================ tmux 窗口编排工具（不在此实现算法）================
FIRST=true
new_win() {
  local label="$1" command runner logfile
  shift
  printf -v command '%q ' "$@"
  logfile="$RUN_DIR/logs/$label.log"
  if [[ "$DRY_RUN" == true ]]; then
    printf '[%s] %s\n' "$label" "$command"
    return
  fi
  printf -v runner 'cd %q && source /opt/ros/humble/setup.bash && source %q && { %s; } 2>&1 | tee %q; exec bash' \
    "$WS" "$WS/install/setup.bash" "$command" "$logfile"
  # 显式传入 DDS/ROS 域等环境，避免已有 tmux 服务保留旧环境。
  local env_args=(env "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" PYTHONUNBUFFERED=1)
  [[ -z "${CYCLONEDDS_URI:-}" ]] || env_args+=("CYCLONEDDS_URI=$CYCLONEDDS_URI")
  if [[ "$FIRST" == true ]]; then
    tmux new-session -d -x 220 -y 50 -s "$SESSION" -n "$label" "${env_args[@]}" bash -lc "$runner"
    FIRST=false
  else
    tmux new-window -t "$SESSION:" -n "$label" "${env_args[@]}" bash -lc "$runner"
  fi
}

# ================ bag 输入适配（MultiEchoLaserScan -> /scan_raw）================
# 取每个波束的第 ECHO_INDEX 个回波；缺失/越界/非有限以及等于 range_max 的
# 60.0 m 无回波哨兵都置 0（RF2O 只把 0 当作无效距离）。同窗口发布
# base_footprint -> horizontal_laser_link 静态 TF（z=0.26 与仿真 URDF 一致）。
new_win "BagInput" ros2 launch cartographer_bag_tools bag_laser_input.launch.py \
  use_sim_time:=true input_topic:=/horizontal_laser_2d output_topic:=/scan_raw \
  echo_index:=$ECHO_INDEX drop_at_range_max:=true

# ================ RF2O 激光里程计（/scan_raw -> /odom + odom→base_footprint TF）================
# 与仿真脚本完全相同的节点/参数；不启动 Gazebo 或 wheel odometry。
new_win "RF2O" ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  laser_scan_topic:=/scan_raw odom_topic:=/odom base_frame_id:=base_footprint \
  odom_frame_id:=odom publish_tf:=true use_sim_time:=true

# ================ 扫描中间层 ScanTF（原时间戳 /scan_raw -> /scan）================
new_win "ScanTF" ros2 launch scan_tf_gate scan_tf_gate.launch.py use_sim_time:=true

# ================ slam_toolbox 2D SLAM（在线建图 + map→odom TF）================
# 复用 mapping_rf2o_2dlidar_sim.sh 的 slam_toolbox_2d_params.yaml，不另调一套参数。
new_win "SLAM" ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true "slam_params_file:=$SLAM_PARAMS"

# ================ RViz 可视化 slam_toolbox 建图（/map、/scan、TF，无机器人模型）================
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py \
    use_sim_time:=true "rviz_config:=$RVIZ_CONFIG" rviz_name:=rviz2_bag
fi

# ================ bag 回放（最后启动，delay 等待节点发现）================
# 只回放 horizontal_laser_2d；--clock 把 bag 的采集时间发布为 /clock，
# 所有节点 use_sim_time:=true，因此 TF、扫描和地图使用 2014/2016 的 bag 时间。
# 回放结束且 save_map:=true 时，同一窗口再调用 map_saver_cli 保存地图。
new_win "Bag" bash "$HELPER" \
  "$BAG_PATH" "$RATE" "$PLAY_DELAY" "$START_OFFSET" "$SAVE_MAP" "$MAP_PREFIX" "$RUN_DIR"

# ================ 启动完成：查看日志与统一停止命令 ================
if [[ "$DRY_RUN" == false ]]; then
  echo "Started $SESSION: Cartographer bag $(basename -- "$BAG_PATH")"
  echo "Windows: BagInput | RF2O | ScanTF | SLAM$([[ "$RVIZ" == true ]] && echo ' | RViz') | Bag"
  echo "Bag replay: rate=$RATE, echo_index=$ECHO_INDEX, save_map=$SAVE_MAP"
  echo "Logs/maps: $RUN_DIR"
  echo "View logs: tmux attach -t $SESSION"
  echo "Stop: bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --stop"
fi
