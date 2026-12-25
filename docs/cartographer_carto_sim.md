# Cartographer 仿真建图 — `2dslam/mapping_carto_2dlidar_sim.sh`

> 传感器标识 `2dlidar`：二维单线激光雷达直接二维建图（`/scan_raw` LaserScan + `/imu` + `/odom_sim`），不做 3D 点云切层投影。MID360 三维雷达版本请用 `2dslam/mapping_carto_mid360_sim.sh`。

对应 `2dslam/mapping_rf2o_2dlidar_sim.sh` 的 Cartographer 版本：在 WSL2 Ubuntu 22.04 / ROS 2 Humble 中，
用 **Gazebo + Cartographer 2D**（不再用 RF2O / slam_toolbox / 回波适配器）完成在线建图，
并保留原脚本的 Nav2 + HGVD 自主探索和 RViz 可视化。

## 1. 数据流

```text
Gazebo (get_urdf/gazebo_worlds_launch.py, robot=diff_robot_2d_laser_odom)
  ├─ /scan_raw  sensor_msgs/LaserScan, frame laser, 720 线, 10 Hz, 0.05–25 m ─► cartographer_node (scan)
  ├─ /imu       sensor_msgs/Imu, 200 Hz ──────────────────────────────────────► cartographer_node (imu)
  ├─ /odom_sim  nav_msgs/Odometry, Gazebo diff_drive 轮式里程计 ───────────────► cartographer_node (odom 先验)
  ├─ /clock, /tf_static (base_footprint→base_link→laser/imu, robot_state_publisher)
  └─ /cmd_vel ← Gazebo diff_drive
        ↑
cartographer_node (cartographer_bag_tools/cartographer_sim_launch.py)
  ├─ 输入 /scan_raw + /imu + /odom_sim；配置 config/cartographer_sim_2d.lua
  ├─ 输出 /submap_list、/scan_matched_points2、TF map→odom→base_footprint
  │     （current URDF 的 publish_odom_tf=false，由 Cartographer 拥有 odom 帧）
  ├─ cartographer_occupancy_grid_node → /map（Cartographer 原始概率 OccupancyGrid）
  ├─ occupancy_grid_threshold_node → /map_hgvd（仅 HGVD：概率值归一为 0/100/-1）
  └─ nav2_planner_bringup/tf_to_odom.py → /odom（由 odom→base_footprint TF 派生的 Odometry，给 Nav2）
        │
/scan_raw → scan_tf_gate → /scan（原时间戳，仅给 Nav2 costmap / RViz / HGVD；不喂给 Cartographer）
/map + TF → Nav2 → /cmd_vel_nav → velocity_smoother → /cmd_vel → Gazebo
/map_hgvd + TF → HGVD Explorer → Nav2 navigate_to_pose（可选自主探索）
```

关键点：

- `cartographer_node` 直接订阅 Gazebo 的 `/scan_raw`、`/imu`，并通过 remap 将 Cartographer 的
  `odom` 输入指到 `/odom_sim`；`use_odometry=true` 把轮式里程计当作运动先验。
- `cartographer_sim_2d.lua`：`tracking_frame=base_footprint`、`published_frame=base_footprint`、
  `odom_frame=odom`、`provide_odom_frame=true`。因此 Cartographer 自己发布
  `map→odom→base_footprint`，**不再依赖 RF2O 提供 odom TF**。
- **ScanTF 只做下游 `/scan` 输出**：Cartographer 消费原始 `/scan_raw`，不会形成
  “等 Cartographer 的 odom TF 才放行扫描”的循环依赖。ScanTF 的 `expired/overflow` 仅启动首帧为 1。
- Nav2 的 `controller_server` / `velocity_smoother` 需要 `/odom` 话题；`tf_to_odom.py` 从 Cartographer
  的 `odom→base_footprint` TF 生成它（稳定后约 10 Hz）。Nav2 的 local/global costmap 继续订阅 `/scan`，
  `/odom` 只用于速度反馈/里程计话题。
- **HGVD 的 `/map_hgvd` 适配**：Cartographer `cartographer_occupancy_grid_node` 的 `/map` 是概率占用值，
  空闲格常见为 `33`、未知 `-1`，而 HGVD 源码 `explorer.cpp` 只将精确 `0` 当空闲、`>=65` 当占据。
  若不处理，HGVD 会把机器人起点当成 unknown（实测日志：`Robot start is occupied, unknown or outside the map`），
  无法开始探索。`occupancy_grid_threshold.py` 因此把原始 `/map` 归一为：`<0→-1`，
  `0..64→0`，`>=65→100`，发布 `/map_hgvd`；HGVD 用已有 launch 参数 `map_topic:=/map_hgvd` 订阅。
  **原始 `/map` 和 HGVD 源码都不改**，Nav2/RViz 继续用原始 `/map`。

## 2. 新增/更新文件

WSL `/home/ros/rosws/LIO_Nav2_ROS2` 内：

| 文件 | 作用 |
|---|---|
| `scripts/2dslam/mapping_carto_2dlidar_sim.sh` | 主脚本：tmux 编排 Gazebo/Cartographer/ScanTF/Nav2/HGVD/两个 RViz 窗口；`--stop` 与 RF2O 仿真版一样调用 `helper/kill_all.sh` |
| `src/tools/cartographer_bag_tools/config/cartographer_sim_2d.lua` | 仿真的 Cartographer 2D 配置（LaserScan + IMU + /odom_sim，2D 子图/回环检测参数） |
| `src/tools/cartographer_bag_tools/launch/cartographer_sim_launch.py` | 启动 `cartographer_node`、`cartographer_occupancy_grid_node`、`occupancy_grid_threshold_node`、`tf_to_odom.py` |
| `src/tools/cartographer_bag_tools/scripts/occupancy_grid_threshold.py` | 仅给 HGVD 的概率地图归一化节点（`/map` → `/map_hgvd`） |
| `src/tools/cartographer_bag_tools/rviz/cartographer_bag_carto.rviz` | 复用作 rviz-slam 窗口视图（`/map`、`/scan_matched_points2`、RobotModel、TF） |
| `docs/cartographer_carto_sim.md` | 本文档 |

`cartographer_bag_tools` 需重新构建以安装新 config/launch/executable：
```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
colcon build --packages-select cartographer_bag_tools
source install/setup.bash
```
原有 `2dslam/mapping_rf2o_2dlidar_sim.sh`、RF2O、slam_toolbox、scan_tf_gate、Nav2、HGVD 源码及参数均未改动。

## 3. 用法

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh          # 等价的 gazebo_gui:=false rviz:=true hgvd:=true navigation_enabled:=true
tmux attach -t mapping_carto_sim           # Ctrl-b n/p 切换窗口；Ctrl-b d 脱离
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop   # 与 2dslam/mapping_rf2o_2dlidar_sim.sh --stop 完全一致：调用 helper/kill_all.sh
```

与 `2dslam/mapping_rf2o_2dlidar_sim.sh` 相同的参数（`key:=value`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `world:=` | `office_cpr` | Gazebo 世界名（来自 `/mnt/d/dataset/SLAM/gazebo_worlds/worlds`） |
| `world_path:=` | 空 | 世界文件绝对路径（覆盖 `world:=`） |
| `spawn_x:=` `spawn_y:=` `spawn_z:=` `spawn_yaw:=` | `0.0 0.0 0.10 0.0` | 机器人出生位姿 |
| `gazebo_gui:=` | `false` | 是否打开 Gazebo GUI |
| `rviz:=` | `true` | 是否打开 rviz-slam（Cartographer 视图）与 RViz（Nav2/HGVD 视图） |
| `hgvd:=` | `true` | 是否启动 HGVD 自主探索 |
| `navigation_enabled:=` | `true` | `false` 时 HGVD 只预览拓扑/候选，不派发 Nav2 目标 |
| `return_to_start:=` | `true` | 探索无候选时返回起点 |
| `hgvd_params_file:=` | HGVD `config/hgvd_lio_sim.yaml` | HGVD 参数（脚本额外传入 `map_topic:=/map_hgvd`） |
| `goal_xy_tolerance:=` | `0.05` | Nav2 末端 XY 容差 |
| `--dry-run` | — | 只打印各窗口将执行的命令 |

只需纯建图、不探索时可设 `hgvd:=false navigation_enabled:=false`；无显示环境可加 `rviz:=false`。
脚本只做启动编排，没有自动保存（与 `2dslam/mapping_rf2o_2dlidar_sim.sh` 一样是常驻在线建图）。
需要保存当前仿真轨迹时可参考：

```bash
source /opt/ros/humble/setup.bash
source /home/ros/rosws/LIO_Nav2_ROS2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
D=/home/ros/rosws/LIO_Nav2_ROS2/output/cartographer_carto_sim/my_map
mkdir -p "$D"
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory '{trajectory_id: 0}'
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$D/map.pbstream', include_unfinished_submaps: true}"
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename "$D/map.pbstream" -map_filestem "$D/map" -resolution 0.05
sed -i 's|^image:.*|image: map.pgm|' "$D/map.yaml"
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop
```

`/finish_trajectory` 之后 Cartographer 停止更新地图/TF；如果 Nav2/HGVD 仍在运行，controller_server
会打印 `Transform data too old when converting from map to odom`，这是停止轨迹后的预期日志。
保存完成后再 `--stop` 即可（`helper/kill_all.sh` 是强制清理，不能指望它触发写状态）。

## 4. 实际联调验证（2026-12-25，WSL2）

1. **无头冒烟（`gazebo_gui:=false rviz:=false hgvd:=false navigation_enabled:=false`）**
   - Gazebo 正常加载 `office_cpr.world` 并生成 `diff_robot_2d_laser_odom`。
   - 实测 `/scan_raw≈9.95 Hz`、`/imu≈198 Hz`、`/odom_sim≈29.4 Hz`；Cartographer 日志三路输入速率正常并
     `Inserted submap (0,0)`。`/scan≈9.95 Hz`、`/map≈0.92 Hz`、稳定后 `/odom≈9.9 Hz`（TF 桥接）。
   - 在线的 `/scan_raw` 有 1 个 publisher、2 个 subscriber（Cartographer + ScanTF）；`/scan` 1→2；
     `/imu` 1→1；`/odom_sim` 1→1（Cartographer）；`/odom` 1→2（tf_to_odom）。
   - `tf2_echo map base_footprint`、`tf2_echo odom base_footprint` 均能输出带 Gazebo 时间的位姿；
     `base_footprint→laser` 为 `[0,0,0.26]` 静态变换。`/map` 为 698×354（0.05 m/格）的正常栅格。
   - Nav2 `planner_server/controller_server/bt_navigator/behavior_server/velocity_smoother`
     五个生命周期节点均为 `active [3]`；local costmap 240×240、global costmap 702×355 正常生成。
   - ScanTF 在 Cartographer 开始输出 TF 后正常放行 `/scan`（约 10 Hz），仅启动时 `expired/overflow=1`。

2. **HGVD 联调（`gazebo_gui:=false rviz:=false`，最终带 `/map_hgvd` 适配）**
   - 机器人成功从起点移动到探索视点并到达，日志示例：
     `Recorded home pose (0.007, 0.001), yaw 0.000 rad in map`；
     `Navigating to HGVD viewpoint (5.125, 0.225)`；
     `HGVD exploration point reached (distance 0.055 m)`；
     `HGVD goal finalized: reached`；随后继续派发下一个视点。
   - 观察时刻 `/odom` 位置约 `(6.642, 0.991)`，Gazebo `/odom_sim` 约 `(6.676, 1.011)`（x 差 3.4 cm、
     y 差 2 cm）；`/cmd_vel.linear.x≈0.12`（Nav2 配置的巡航速度）；Cartographer `/map` 随探索增长
     （约 697×353 → 730×356 → 保存时 781×356）。
   - `/map_hgvd` 实测值只有 `{-1, 0, 100}`（某次 730×356：free 87696、occupied 2452、unknown 169732）；
     HGVD 日志不再出现 `Robot start is occupied...`，说明适配生效。
   - 联调约 2 分 20 秒后调用 `/finish_trajectory` + `/write_state` + `cartographer_pbstream_to_ros_map`
     成功保存：`map.pbstream` 1,445,528 B、`map.pgm` 781×356、7 个子图。测试产物与 tmux 日志副本在
     工作区 `cartographer_carto_sim_test/`（仅冒烟测试的部分探索地图，不是完整世界地图）。
   - Cartographer/阈值适配节点日志 `WARN/ERROR=0`，无 `Dropped earlier points`。

3. **默认完整模式（不带任何参数，`rviz:=true hgvd:=true navigation_enabled:=true`）**
   - 已实际启动：两个 RViz 进程 + Gazebo + Cartographer + ScanTF + Nav2 + HGVD。
   - HGVD 记录 home 并派发视点；机器人 `/odom` 从 0 移到约 `(3.945, 0.989)`，Gazebo 真值约
     `(4.224, 0.996)`，说明探索和运动链路在默认模式下也已工作。与 RF2O 版一样，默认参数只要求 Gazebo GUI=false。

## 5. 已知提示（不阻塞建图）

| 提示 | 说明 |
|---|---|
| Nav2 启动最初 1~2 s：`Timed out waiting for transform ... map ... does not exist`、`Robot is out of bounds of the costmap!`、`Sensor origin ... out of map bounds` | Gazebo 刚生成、Cartographer 还没产出第一版 `/map`/TF；之后 costmap 自动 Resizing 并正常导航 |
| `/clock` 从 0 跳到 Gazebo 时间时：`Detected jump back in time` | 与所有 `use_sim_time:=true` 的仿真脚本相同，一次提示 |
| HGVD 收尾/换目标很快时，Nav2 BT 打印 `Failed to get result for follow_path in node halt!` | HGVD 快速取消刚结束/已到达的目标时 Nav2 行为树内部日志；随后仍正常 `Goal canceled`/继续新目标或到达。实测机器人持续移动并成功到达视点 |
| 偶发 `Control loop missed its desired rate` / `Planner loop missed its desired rate` / `Behavior Tree tick rate ... exceeded` | WSL2 在 Gazebo+两个 RViz+Nav2 并发时的实时性提示，非致命；可 `rviz:=false` 降低负载 |
| RViz：`GLSL link result : active samplers with a different type...` | WSLg 软件 OpenGL 驱动的提示，RViz 继续运行；与之前的 RF2O sim / bag 运行一致，不影响 `/map` 和保存的地图 |
| `/finish_trajectory` 后（Nav2 尚在运行）`Transform data too old when converting from map to odom` | 停止轨迹后 Cartographer 不再更新 map→odom TF 的预期结果；保存完请 `--stop` |

注意：Cartographer 原生 `/map` 的值是概率（如 33），不要把它直接与 slam_toolbox 的 `{0,-1,100}` 地图做数值比较；
Nav2 能正常按概率解释，HGVD 则必须通过 `/map_hgvd` 适配。
