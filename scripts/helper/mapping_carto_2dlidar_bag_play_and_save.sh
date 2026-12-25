#!/usr/bin/env bash
# mapping_carto_2dlidar_bag.sh 的 Bag 窗口助手：
#   1) ros2 bag play <bag> --clock --topics horizontal_laser_2d imu
#   2) 正常回放结束后调用 Cartographer 的 /finish_trajectory、/write_state
#   3) 用 cartographer_pbstream_to_ros_map 从 .pbstream 导出 map.pgm / map.yaml
# 用法（由主脚本调用）：
#   mapping_carto_2dlidar_bag_play_and_save.sh <bag_path> <rate> <delay> \
#       <start_offset|""> <save_map:true|false> <run_dir>
set -o pipefail

if [[ $# -ne 6 ]]; then
  echo "usage: $0 <bag_path> <rate> <delay> <start_offset|''> <save_map> <run_dir>" >&2
  exit 2
fi
BAG_PATH="$1"
RATE="$2"
DELAY="$3"
START_OFFSET="$4"
SAVE_MAP="$5"
RUN_DIR="$6"
MAP_PREFIX="$RUN_DIR/map"
PBSTREAM="$MAP_PREFIX.pbstream"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

PLAY_ARGS=(--clock --rate "$RATE" --delay "$DELAY" --disable-keyboard-controls)
[[ -z "$START_OFFSET" ]] || PLAY_ARGS+=(--start-offset "$START_OFFSET")
# Cartographer 官方 backpack_2d.lua：水平多回波雷达 + IMU；两话题都在 bag 中。
PLAY_ARGS+=(--topics horizontal_laser_2d imu)

echo "[Bag] ros2 bag play $BAG_PATH ${PLAY_ARGS[*]}"
rc=0
ros2 bag play "$BAG_PATH" "${PLAY_ARGS[@]}" || rc=$?
printf '%s\n' "$rc" > "$RUN_DIR/playback.exit"
echo "[Bag] playback exit=$rc"

if [[ "$rc" -ne 0 ]]; then
  echo "[Bag] playback did not finish normally; state/map not saved"
  exit "$rc"
fi
if [[ "$SAVE_MAP" != true ]]; then
  echo "[Bag] playback finished; save_map=false, state/map not saved"
  exit 0
fi

# /clock stops with the bag. It does not stop Cartographer's service handlers.
# Let the last queued messages be processed, then freeze the trajectory explicitly.
sleep 3
echo "[Bag] finishing Cartographer trajectory 0"
finish_rc=0
timeout 60 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory \
  '{trajectory_id: 0}' 2>&1 | tee "$RUN_DIR/logs/finish_trajectory.log" || finish_rc=$?
printf '%s\n' "$finish_rc" > "$RUN_DIR/finish_trajectory.exit"
if [[ "$finish_rc" -ne 0 ]] || ! grep -Fq 'StatusResponse(code=0' "$RUN_DIR/logs/finish_trajectory.log"; then
  echo "[Bag] /finish_trajectory failed (rc=$finish_rc)"
  exit 1
fi
sleep 1

echo "[Bag] writing Cartographer state -> $PBSTREAM"
write_rc=0
timeout 120 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$PBSTREAM', include_unfinished_submaps: true}" 2>&1 \
  | tee "$RUN_DIR/logs/write_state.log" || write_rc=$?
printf '%s\n' "$write_rc" > "$RUN_DIR/write_state.exit"
if [[ "$write_rc" -ne 0 ]] || ! grep -Fq 'StatusResponse(code=0' "$RUN_DIR/logs/write_state.log" \
    || [[ ! -s "$PBSTREAM" ]]; then
  echo "[Bag] /write_state failed (rc=$write_rc) or pbstream missing/empty"
  exit 1
fi
echo "[Bag] pbstream saved ($(stat -c %s "$PBSTREAM") bytes)"

echo "[Bag] exporting ROS map from Cartographer pbstream -> $MAP_PREFIX.pgm/.yaml"
convert_rc=0
timeout 300 ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename "$PBSTREAM" -map_filestem "$MAP_PREFIX" -resolution 0.05 2>&1 \
  | tee "$RUN_DIR/logs/pbstream_to_ros_map.log" || convert_rc=$?
printf '%s\n' "$convert_rc" > "$RUN_DIR/pbstream_to_map.exit"
if [[ "$convert_rc" -ne 0 ]] || [[ ! -s "$MAP_PREFIX.pgm" ]] || [[ ! -s "$MAP_PREFIX.yaml" ]]; then
  echo "[Bag] cartographer_pbstream_to_ros_map failed (rc=$convert_rc)"
  exit 1
fi
# cartographer_pbstream_to_ros_map 把 map_filestem 的绝对路径写进 yaml 的 image 字段；
# 改为相对文件名，整个 run_dir 可搬移，也与此前 map_saver_cli 的 map.yaml 一致。
sed -i "s|^image:.*|image: $(basename -- "$MAP_PREFIX").pgm|" "$MAP_PREFIX.yaml"
echo "[Bag] saved: $PBSTREAM, $MAP_PREFIX.pgm, $MAP_PREFIX.yaml"
echo "[Bag] Cartographer native map export exit=0"
exit 0
