#!/usr/bin/env bash
# ============================================================
# Cartographer 2D 建图 — 2D LiDAR（单线激光雷达）直接二维建图，ROS2 bag 回放版
# 传感器标识 2dlidar：直接读取水平 2D LaserScan 回波，不做三维点云切层投影。
# 使用安装的 Cartographer 官方 backpack_2d 配置与 URDF（为这批 Deutsches
# Museum backpack 数据准备），不经过 RF2O / slam_toolbox / RF2O 的 LaserScan 适配器：
#   bag /horizontal_laser_2d (MultiEchoLaserScan) ─┐
#   bag /imu (Imu, 200 Hz, frame imu_link) ─────────┤
#   /clock (bag 原始采集时间) ──────────────────────┤
#                                                   └─► cartographer_node
#                                                         ├─► /map (cartographer_occupancy_grid_node)
#                                                         ├─► /submap_list, /scan_matched_points2...
#                                                         └─► TF map → odom → base_link
#   robot_state_publisher（官方 backpack_2d.urdf） ─► TF base_link → imu_link / horizontal_laser_link
#   RViz（Map + /scan_matched_points2 + RobotModel + TF）
#
# cartographer_node 原生订阅 sensor_msgs/MultiEchoLaserScan；官方
# backpack_2d.lua 设置 num_multi_echo_laser_scans=1，launch 中把 echoes
# 重映射到 /horizontal_laser_2d，并使用 IMU 与 num_subdivisions_per_laser_scan=10 /
# num_accumulated_range_data=10。不使用外部 /odom，也不需要 vertical_laser_2d。
#
# 回放结束后由助手依次调用：
#   /finish_trajectory (trajectory_id=0)
#   /write_state → <run_dir>/map.pbstream
#   cartographer_pbstream_to_ros_map → <run_dir>/map.pgm + map.yaml
#
# 用法：
#   bash scripts/2dslam/mapping_carto_2dlidar_bag.sh <bag 名或绝对路径> [选项]
#   bash scripts/2dslam/mapping_carto_2dlidar_bag.sh b0-2014-07-11-10-58-16
#   bash scripts/2dslam/mapping_carto_2dlidar_bag.sh /mnt/d/dataset/SLAM/cartographer/b2-2016-04-27-12-31-41
#   bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --stop       # 只关闭本脚本的 tmux 会话
# 选项（与 mapping_rf2o_2dlidar_bag.sh / mapping_rf2o_2dlidar_sim.sh 的 key:=value 风格一致）：
#   rate:=1.0          回放倍率（>0）
#   rviz:=true         RViz 开关
#   save_map:=true     回放正常结束后保存 map.pbstream 并导出 map.pgm/map.yaml
#                      （false 时只回放，不调用退出/保存服务）
#   delay:=8.0         回放前等待时间 [s]，让 Cartographer/RViz 启动并完成 DDS 发现
#   start_offset:=N    从 bag 第 N 秒开始（预览调试用）
#   run_dir:=<path>    日志、pbstream、地图与退出标记目录；默认 output/cartographer_carto/<bag 名>
#   --dry-run          只打印将执行的命令
#   -h / --help        打印本帮助
# 运行：
#   tmux attach -t mapping_carto_bag   （Ctrl-b n/p 切换，Ctrl-b d 脱离）
#   cat <run_dir>/logs/Cartographer.log
#   cat <run_dir>/playback.exit         # 0 = ros2 bag play 正常回放完
#   cat <run_dir>/finish_trajectory.exit / write_state.exit / pbstream_to_map.exit
# 输出：
#   <run_dir>/map.pbstream             # Cartographer 原生状态（完整位姿图/子图，可离线重载）
#   <run_dir>/map.pgm, map.yaml        # 由 pbstream 离线导出的 0.05 m 栅格地图
#   <run_dir>/logs/*.log, run_info.txt
# ============================================================
set -e

SESSION=mapping_carto_bag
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
usage() { sed -n '2,/^set -e$/p' "${BASH_SOURCE[0]}" | sed '$d' | sed 's/^# \{0,1\}//'; }
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
set -o pipefail

# ================ 默认参数 ================
DATASET_ROOT="${DATASET_ROOT:-/mnt/d/dataset/SLAM/cartographer}"
OUTPUT_ROOT="${OUTPUT_ROOT:-$WS/output/cartographer_carto}"
BAG_ARG=""
RATE=1.0
RVIZ=true
SAVE_MAP=true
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
    delay:=*) PLAY_DELAY="${arg#delay:=}" ;;
    start_offset:=*) START_OFFSET="${arg#start_offset:=}" ;;
    run_dir:=*) RUN_DIR="${arg#run_dir:=}" ;;
    --dry-run) DRY_RUN=true ;;
    -h|--help) usage; exit 0 ;;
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
  echo "用法: bash scripts/2dslam/mapping_carto_2dlidar_bag.sh <bag 名或绝对路径> [rate:=1.0] [rviz:=true|false] [save_map:=true|false]"
  echo "可用数据集（$DATASET_ROOT）:"
  find "$DATASET_ROOT" -mindepth 1 -maxdepth 1 -type d -printf '  %f\n' 2>/dev/null | sort || true
  exit 2
fi
[[ "$RVIZ" =~ ^(true|false)$ && "$SAVE_MAP" =~ ^(true|false)$ ]] || {
  echo "rviz/save_map must be true or false"; exit 2; }
[[ "$RATE" =~ ^[0-9]*\.?[0-9]+$ ]] && awk -v r="$RATE" 'BEGIN { exit !(r > 0) }' || {
  echo "rate must be > 0"; exit 2; }
[[ "$PLAY_DELAY" =~ ^[0-9]*\.?[0-9]+$ ]] || { echo "delay must be >= 0"; exit 2; }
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
for topic in horizontal_laser_2d imu; do
  grep -Eq "name:[[:space:]]*/?${topic}[[:space:]]*$" "$BAG_PATH/metadata.yaml" || {
    echo "Bag has no $topic topic: $BAG_PATH"; exit 2; }
done

RUN_DIR="${RUN_DIR:-$OUTPUT_ROOT/$BAG_NAME}"
mkdir -p "$RUN_DIR/logs"
RUN_DIR="$(cd -- "$RUN_DIR" && pwd)"
HELPER="$SCRIPT_DIR/../helper/mapping_carto_2dlidar_bag_play_and_save.sh"
BRINGUP="$(ros2 pkg prefix --share nav2_planner_bringup)"
BAG_TOOLS_SHARE="$(ros2 pkg prefix --share cartographer_bag_tools)"
RVIZ_CONFIG="$BAG_TOOLS_SHARE/rviz/cartographer_bag_carto.rviz"
CARTO_SHARE="$(ros2 pkg prefix --share cartographer_ros)"
[[ -d "$CARTO_SHARE/configuration_files" && -f "$CARTO_SHARE/urdf/backpack_2d.urdf" ]] || {
  echo "cartographer_ros official backpack_2d files not found"; exit 2; }
[[ -f "$RVIZ_CONFIG" && -x "$HELPER" ]] || { echo "Missing RViz config or helper script"; exit 2; }
command -v tmux >/dev/null
if [[ "$DRY_RUN" == false ]] && tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo "Session $SESSION is already running. Stop with: bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --stop"
  exit 1
fi

if [[ "$DRY_RUN" == false ]]; then
  # 清掉上一次的完成标记与旧产物，避免把旧地图/旧成功码误认为本次结果。
  rm -f "$RUN_DIR/playback.exit" "$RUN_DIR/finish_trajectory.exit" \
        "$RUN_DIR/write_state.exit" "$RUN_DIR/pbstream_to_map.exit" \
        "$RUN_DIR/map.pbstream" "$RUN_DIR/map.pgm" "$RUN_DIR/map.yaml"
  {
    echo "bag=$BAG_PATH"
    echo "mapper=cartographer_ros/cartographer_node"
    echo "config=cartographer_ros/configuration_files/backpack_2d.lua"
    echo "urdf=cartographer_ros/urdf/backpack_2d.urdf"
    echo "topics=horizontal_laser_2d,imu,clock"
    echo "rate=$RATE"
    echo "rviz=$RVIZ"
    echo "save_map=$SAVE_MAP"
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

# ================ Cartographer 官方 2D launch（robot_state_publisher + node + occupancy grid）================
# 官方 backpack_2d.launch.py 已把 echoes 重映射到 horizontal_laser_2d，并使用
# official backpack_2d.lua（多回波+IMU）与 backpack_2d.urdf（base_link→laser/imu）。
# 已验证节点 use_sim_time=True；/imu 是该配置使用的输入，因此与水平扫描一起回放。
new_win "Cartographer" ros2 launch cartographer_ros backpack_2d.launch.py use_sim_time:=true

# ================ RViz 可视化 Cartographer 的 /map、/scan_matched_points2、RobotModel、TF ================
if [[ "$RVIZ" == true ]]; then
  new_win "RViz" ros2 launch nav2_planner_bringup rf2o_nav2_rviz.launch.py \
    use_sim_time:=true "rviz_config:=$RVIZ_CONFIG" rviz_name:=rviz2_carto_bag
fi

# ================ bag 回放（最后启动，delay 等待节点发现）================
# --clock 把 bag 原始采集时间发布为 /clock；所有节点 use_sim_time:=true。
# 只回放 cartographer backpack_2d 配置需要的两个话题（及其 /clock），不播 vertical_laser_2d。
# 回放正常结束后：/finish_trajectory → /write_state(map.pbstream) → pbstream 离线导图。
new_win "Bag" bash "$HELPER" \
  "$BAG_PATH" "$RATE" "$PLAY_DELAY" "$START_OFFSET" "$SAVE_MAP" "$RUN_DIR"

# ================ 启动完成：查看日志与统一停止命令 ================
if [[ "$DRY_RUN" == false ]]; then
  echo "Started $SESSION: Cartographer (official backpack_2d) | Cartographer map + matched scan + TF in RViz | Bag"
  echo "Bag replay: rate=$RATE, delay=$PLAY_DELAY, save_map=$SAVE_MAP (topics: horizontal_laser_2d, imu, clock)"
  echo "Logs/state/maps: $RUN_DIR"
  echo "After playback the Bag window calls /finish_trajectory, /write_state, then cartographer_pbstream_to_ros_map."
  echo "View logs: tmux attach -t $SESSION"
  echo "Stop: bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --stop"
fi
