#!/usr/bin/env bash
# mapping_rf2o_2dlidar_bag.sh 的 Bag 窗口助手：
# 回放 Cartographer bag 的 horizontal_laser_2d + /clock，结束后尝试保存 /map。
# 用法（由主脚本调用）：
#   mapping_rf2o_2dlidar_bag_play_and_save.sh <bag_path> <rate> <delay> <start_offset|""> \
#       <save_map:true|false> <map_prefix> <run_dir>
set -o pipefail

if [[ $# -ne 7 ]]; then
  echo "usage: $0 <bag_path> <rate> <delay> <start_offset|''> <save_map> <map_prefix> <run_dir>" >&2
  exit 2
fi
BAG_PATH="$1"
RATE="$2"
DELAY="$3"
START_OFFSET="$4"
SAVE_MAP="$5"
MAP_PREFIX="$6"
RUN_DIR="$7"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

PLAY_ARGS=(--clock --topics horizontal_laser_2d --rate "$RATE" --delay "$DELAY" --disable-keyboard-controls)
[[ -z "$START_OFFSET" ]] || PLAY_ARGS+=(--start-offset "$START_OFFSET")

echo "[Bag] ros2 bag play $BAG_PATH ${PLAY_ARGS[*]}"
rc=0
ros2 bag play "$BAG_PATH" "${PLAY_ARGS[@]}" || rc=$?
printf '%s\n' "$rc" > "$RUN_DIR/playback.exit"
echo "[Bag] playback exit=$rc"

if [[ "$rc" -eq 0 && "$SAVE_MAP" == true ]]; then
  # 给 slam_toolbox 一点时间处理队列里最后几帧并发布最终 /map。
  sleep 3
  echo "[Bag] saving /map -> $MAP_PREFIX.{pgm,yaml}"
  save_rc=0
  ros2 run nav2_map_server map_saver_cli -t /map -f "$MAP_PREFIX" --mode trinary || save_rc=$?
  printf '%s\n' "$save_rc" > "$RUN_DIR/map_saver.exit"
  echo "[Bag] map_saver exit=$save_rc"
  [[ "$save_rc" -eq 0 ]] || exit "$save_rc"
elif [[ "$rc" -eq 0 ]]; then
  echo "[Bag] playback finished; save_map=false, map not saved"
elif [[ -n "$SAVE_MAP" ]]; then
  echo "[Bag] playback did not finish normally (rc=$rc); map not auto-saved"
fi
exit "$rc"
