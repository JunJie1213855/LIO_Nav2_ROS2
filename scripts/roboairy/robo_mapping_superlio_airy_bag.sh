#!/usr/bin/env bash
# 容器内 RoboSense Airy 数据集建图 — Super-LIO 版 (tmux)
# 用法:
#   docker exec -it lio_nav2 ./scripts/roboairy/robo_mapping_superlio_airy_bag.sh [bag路径]
#   docker exec -it lio_nav2 tmux attach -t robo_mapping_superlio
#   docker exec lio_nav2 tmux kill-session -t robo_mapping_superlio

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

SESSION=robo_mapping_superlio
BAG_DIR="${1:-/dataset/robosense/mapping}"

tmux kill-session -t "$SESSION" 2>/dev/null

new_win() {
  tmux new-window -t "$SESSION" -n "$1" \
    "bash -c 'cd $WORKSPACE_ROOT && source install/setup.bash && $2; exec bash'"
}

# ============== 先启动所有节点 ==============

# ============== Super-LIO（自带 RViz） ==============
tmux new-session -d -s "$SESSION" -n "Super-LIO" \
  "bash -c 'source /opt/ros/humble/setup.bash && source install/setup.bash && \
    ros2 launch super_lio robosense_airy.py rviz:=true; exec bash'"

# ============== robot desc ==============
new_win "robot_desc"   "ros2 launch gld_robot_description robosenseAiry_description_launch.py rviz:=false use_sim_time:=true"

# ============== lio interface ==============
new_win "lio_if"       "ros2 launch lio_interface lio_interface_launch.py lio_type:=superlio use_sim_time:=true"

# ============== sensor scan ==============
new_win "sensor"       "ros2 launch sensor_scan_generation sensor_scan_generation_launch.py"

# ============== 3d to 2D ==============
new_win "pc2laser"     "ros2 launch nav2_planner_bringup pointcloud_to_laserscan_launch_robo.py"

# ============== 静态变换 ==============
new_win  "tf_correction" \
  "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --qx 0.7071 --qy -0.7071 --qz 0 --qw 0 \
  --frame-id base_footprint --child-frame-id base_footprint_nav"

# ============== slam toolbox ==============
# new_win "slam_toolbox" "ros2 launch slam_toolbox online_async_launch.py \
#     slam_params_file:=src/bringup/nav2_planner_bringup/config/slam_toolbox_params.yaml"
new_win "slam_toolbox" "ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
    --params-file $WORKSPACE_ROOT/src/bringup/nav2_planner_bringup/config/slam_toolbox_params.yaml \
    -p use_sim_time:=true -p base_frame:=base_footprint_nav"

# ============== slam toolvox 可视化 ==============
new_win "RViz"         "ros2 run rviz2 rviz2 -d src/bringup/nav2_planner_bringup/rviz/nav2.rviz"

# ============== 最后播放 bag ==============
# sleep 3
# tmux new-window -t "$SESSION" -n "bag播放" \
#   "bash -c 'source /opt/ros/humble/setup.bash && \
#     echo \"播放: $BAG_DIR\" && \
#     ros2 bag play $BAG_DIR --clock; exec bash'"

echo "===== RoboSense Airy 数据集建图 — Super-LIO (会话: $SESSION) ====="
echo "窗口: Super-LIO | robot_desc | lio_if | sensor | pc2laser | slam_toolbox | RViz | bag播放"
echo "attach:  docker exec -it lio_nav2 tmux attach -t $SESSION"
echo "停止:    docker exec lio_nav2 tmux kill-session -t $SESSION"
echo ""
echo "与 FAST-LIO 版的关键差异:"
echo "  1. Super-LIO 发布 /lio/odom + /lio/cloud_world"
echo "  2. lio_interface 用 lio_type:=superlio 自动匹配话题"
echo "  3. Super-LIO 自带 RViz (super_lio/rviz/lio.rviz)"
echo ""
echo "保存地图:"
echo "  docker exec lio_nav2 bash -c 'source install/setup.bash && ./scripts/helper/save_map.sh'"
echo "  docker exec lio_nav2 bash -c 'source install/setup.bash && ./scripts/helper/save_pcd.sh'"
