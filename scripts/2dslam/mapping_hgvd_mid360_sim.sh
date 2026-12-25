#!/usr/bin/env bash
# LIO + SLAM Toolbox + Nav2 + HGVD 自主探索
# 容器里没有 gnome-terminal，用 tmux 的多个窗口代替多个终端窗口。
# 用法（宿主机）：
#   xhost +local:docker                          # 允许容器访问 X11（每次开机执行一次）
#   docker exec -it lio_nav2 ./scripts/2dslam/mapping_hgvd_mid360_sim.sh [0|1|2] [最小未知栅格数]
#   docker exec -it lio_nav2 tmux attach -t mapping_sim   # 查看各节点输出
# 第一个参数选择 LIO 算法（缺省 0）:
#   0 = fast-lio   1 = point-lio   2 = super-lio
# HGVD 参数写在 hgvd_lio_sim.yaml 中。第二个参数可临时覆盖其中的最小未知栅格数。
# tmux 快捷键：Ctrl-b n / p 切换窗口，Ctrl-b d 退出查看（节点继续运行）
# 停止全部：docker exec lio_nav2 tmux kill-session -t mapping_sim

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

SESSION=mapping_sim

# 每个窗口：进工作空间 -> source -> 启动节点；节点退出后保留 shell 方便看报错
new_win() { # new_win <窗口名> <命令>
  tmux new-window -t "$SESSION" -n "$1" -c "$WORKSPACE_ROOT" \
    "bash -c 'source install/setup.bash && { $2; }; exec bash'"
}

# ============== LIO 算法选择（脚本第一个参数）==============
# 用法: bash scripts/2dslam/mapping_hgvd_mid360_sim.sh [0|1|2] [最小未知栅格数]
#   0 = fast-lio   (默认)
#   1 = point-lio
#   2 = super-lio
LIO_SEL="${1:-0}"
case "$LIO_SEL" in
  0)
    LIO_WIN="FAST-LIO"
    LIO_CMD="ros2 launch fast_lio_robosense mapping.launch.py"
    LIO_IFACE="ros2 launch lio_interface lio_interface_launch.py"                     # 默认 fastlio
    ;;
  1)
    LIO_WIN="Point-LIO"
    LIO_CMD="ros2 launch point_lio point_lio.launch.py"
    LIO_IFACE="ros2 launch lio_interface lio_interface_launch.py lio_type:=pointlio"
    ;;
  2)
    LIO_WIN="Super-LIO"
    LIO_CMD="ros2 launch super_lio sim_gazebo.py"
    LIO_IFACE="ros2 launch lio_interface lio_interface_launch.py lio_type:=superlio"
    ;;
  *)
    echo "无效参数 '$LIO_SEL'，用法: $0 [0|1|2] [最小未知栅格数]"
    exit 1
    ;;
esac

HGVD_CONFIG="src/planning/exploration/hgvd-exploration/config/hgvd_lio_sim.yaml"
if [[ ! -r "$WORKSPACE_ROOT/$HGVD_CONFIG" ]]; then
  echo "无法读取 HGVD 配置 $HGVD_CONFIG" >&2
  exit 1
fi

MIN_UNKNOWN_REGION_CELLS="${2:-}"
if [[ -n "$MIN_UNKNOWN_REGION_CELLS" && ! "$MIN_UNKNOWN_REGION_CELLS" =~ ^(0|[1-9][0-9]*)$ ]]; then
  echo "最小未知栅格数必须是非负整数" >&2
  exit 1
fi
HGVD_ARGS="params_file:=$HGVD_CONFIG"
if [[ -n "$MIN_UNKNOWN_REGION_CELLS" ]]; then
  HGVD_ARGS+=" min_unknown_region_cells:=$MIN_UNKNOWN_REGION_CELLS"
fi

tmux kill-session -t "$SESSION" 2>/dev/null
killall -9 gzserver gzclient 2>/dev/null

# HGVD 启动专用 RViz，Gazebo 只启动仿真界面。
tmux new-session -d -s "$SESSION" -n "Gazebo" -c "$WORKSPACE_ROOT" \
  "bash -c 'source install/setup.bash && ros2 launch get_urdf get_urdf_launch.py rviz:=false; exec bash'"

new_win "$LIO_WIN" "$LIO_CMD"

# ============== lio interface（按所选 LIO 自动匹配话题）==============
# lio camera -> body => /odom -> livox_frame
new_win "lio_interface" "$LIO_IFACE"

# ============== 中间层转换  ==============
new_win "sensor_scan" "ros2 launch sensor_scan_generation sensor_scan_generation_launch.py"

# ============== 3d点云转2d ==============
new_win "pc2laser" "ros2 launch nav2_planner_bringup pointcloud_to_laserscan_launch.py"

# ============== slam_toolbox 建图 ==============
new_win "slam_toolbox" "ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=true slam_params_file:=src/bringup/nav2_planner_bringup/config/slam_toolbox_params.yaml"

# SLAM Toolbox 提供在线地图。Nav2 旋转和到点判定使用同一距离阈值。
new_win "Nav2" "ros2 launch nav2_planner_bringup nav2_online_launch.py \
    use_sim_time:=true autostart:=true goal_xy_tolerance:=0.25 \
    params_file:=src/bringup/nav2_planner_bringup/config/nav2_2d_exploration_params.yaml"

# 等地图相关 TF 就绪且 Nav2 的生命周期节点全部激活，再派发探索目标。
new_win "Explorer" '
    echo "等待 Nav2 激活…"
    until timeout 5s ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger "{}" 2>/dev/null | grep -Fq "success=True"; do
      sleep 1
    done
    ros2 launch hgvd_exploration explore.launch.py rviz:=true '"$HGVD_ARGS"

echo "已在 tmux 会话 '$SESSION' 中启动全部节点 (LIO: $LIO_WIN)。"
echo "查看输出: tmux attach -t $SESSION   (Ctrl-b n/p 切换窗口, Ctrl-b d 退出)"
echo "全部停止: tmux kill-session -t $SESSION"
