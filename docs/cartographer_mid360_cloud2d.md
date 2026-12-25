# MID360 仿真 Cartographer 为什么没有收到 2D 点云 + 修复记录

> 历史说明：本文记录修复过程，其中提到的手动单进程 `*_single.sh` 入口已在后续版本移除；当前脚本与用法以 `scripts/README.md` 为准。

> 传感器标识 `mid360`：这是三维 MID360 激光雷达的切层投影二维建图链路。`pointcloud_to_cloud2d` 将 `/livox/lidar` 的 0.3–2.0 m 高度切片压平为 `z=0` 的 `/cloud_2d (PointCloud2)`，Cartographer 通过 `points2` 消费；不是 2D 单线雷达直接建图（后者脚本带 `2dlidar` 标识）。

针对 `scripts/2dslam/mapping_carto_mid360_sim.sh` 与 `scripts/2dslam/mapping_carto_mid360_sim_single.sh`。
目标：Cartographer 2D 的输入是**压缩到 2D 的 `sensor_msgs/PointCloud2`**（不是 `sensor_msgs/LaserScan`）。

## 1. 根因：脚本/配置订阅的是 `/scan` LaserScan，不是 2D 点云

两个旧脚本都沿用旧版 Cartographer 流程：

- 完整版 `cartographer_mid360_sim.sh` 调用 `nav2_planner_bringup/cartographer_mapping_launch.py`
  + `cartographer_bag_tools/config/cartographer_mapping.lua`（该 launch 现在从 cartographer_bag_tools 的 config 目录加载）：
  - `num_laser_scans = 1`、`num_point_clouds = 0`
  - remap 只有 `scan -> /scan`、`imu -> /livox/imu`、`odom -> /odom`
  - **没有 `points2` remap**
- 单进程版 `cartographer_mid360_sim_single.sh` 调用 `nav2_planner_bringup/cartographer_simple_launch.py`
  + `cartographer_bag_tools/config/cartographer_simple.lua`：同样是 `num_laser_scans=1`、`num_point_clouds=0`，只 remap `scan`、`imu`。
- `num_point_clouds=0` 时 `cartographer_node` 根本不会创建 PointCloud2 订阅；即使你自己发布一个 2D `PointCloud2`
  话题，它也不会收到。Cartographer 点云输入的话题名固定是 `points2`（见
  `/opt/ros/humble/include/cartographer_ros/node_constants.h` 的 `kPointCloud2Topic = "points2"`），
  只有 `num_point_clouds=1` + `points2` remap 才会订阅。
- 两个旧脚本只启动 `pointcloud_to_laserscan`（节点名 `Pointcloud2d_3d`）：它输出的 `/scan`
  类型是 **`sensor_msgs/LaserScan`**，不是 `PointCloud2`；`/registered_scan`、`/lidar_frame_pcd`
  虽然仍是 `PointCloud2`，但都是 3D 点云，仓库里原本没有把它压平成 2D `PointCloud2` 的节点。
  所以按“2D 点云输入”目标看，**旧链路没有产生这种数据，Cartographer 也没有订阅它**。

旧运行日志（`2dslam/mapping_carto_mid360_sim.sh`，故障时）也印证了它实际走的是 LaserScan：

```text
Queue waiting for data: (0, odom)     ... 18:21:07 — 18:21:12
Queue waiting for data: (0, scan)     ... 18:21:12 — 18:21:20
All sensor data for trajectory 0 is available ...
Inserted submap (0, 0).
imu rate: 151.93 Hz
odom rate: 10.00 Hz
scan rate: 10.00 Hz
```

也就是说 Cartographer 最终确实收到了 `/scan (LaserScan)`、`/livox/imu`、`/odom` 并插入了子图，但它收到的是 LaserScan，
不是你要的 2D 点云。另外，它以前要等 `lio_interface` 拿到 `base_footprint→livox_frame` TF（刚启动时
robot_state_publisher 还没起来）以及等 odom/scan 队列齐全才开始处理，所以前 ~20 s 一直打印 `Queue waiting for data`。
修复后点云输入在启动约 5 s 内就进入 Cartographer。

附带说明（非根因）：旧完整脚本调用 `fast_lio_robosense mapping.launch.py` 没传 `use_sim_time:=true`（默认 false），
且 get_urdf / FAST-LIO 的 RViz 默认都开着；旧 `pointcloud_to_laserscan` 日志里 `/scan` 上到 RViz 的
`RELIABILITY_QOS_POLICY` incompatible 只是 RViz 显示 QoS 不匹配，不影响 Cartographer 的 LaserScan 输入。
这些也一并整理到新脚本中。

## 2. 修复内容

新增文件（均在 `cartographer_bag_tools` 包，已重新 `colcon build --packages-select cartographer_bag_tools`）：

| 文件 | 作用 |
|---|---|
| `scripts/pointcloud_to_cloud2d.py`（安装为 `pointcloud_to_cloud2d_node`） | **3D `PointCloud2` → 2D `PointCloud2`**：输入 frame `livox_frame`，保留高度 `[0.3, 2.0] m` 且距离 `[0.05, 40.0] m` 内的点，`z` 置 `0`，保留 `x,y,intensity` 字段、原始 header 时间戳/frame，输出 `/cloud_2d`。约 3490 点/帧 → 约 2078 点/帧，10 Hz。 |
| `config/cartographer_mid360_full.lua` | 完整链路配置：在旧 `cartographer_mapping.lua` 基础上只把输入类型改为 `num_laser_scans=0`、`num_point_clouds=1`；`tracking_frame=base_footprint`、`published_frame=odom`、`provide_odom_frame=false`、`use_odometry=true`、IMU/2D/回环参数保持原样。 |
| `launch/cartographer_mid360_full_launch.py` | 启动 `cartographer_node`（`points2:=/cloud_2d`、`imu:=/livox/imu`、`odom:=/odom`）+ `cartographer_occupancy_grid_node`。 |
| `config/cartographer_mid360_single.lua` | 单进程无外部 odom 配置：在旧 `cartographer_simple.lua` 基础上只改为 `num_laser_scans=0`、`num_point_clouds=1`；Cartographer 自己发布 `map→odom→base_footprint`。 |
| `launch/cartographer_mid360_single_launch.py` | 启动 `cartographer_node`（`points2:=/cloud_2d`、`imu:=/livox/imu`）+ occupancy grid + `tf_to_odom.py`（把 Cartographer TF 桥接为 `/odom`）。 |
| `launch/pointcloud_to_cloud2d_launch.py` | 启动压缩节点，可用参数 `input_topic`、`output_topic`、`input_frame`、`min_height`、`max_height`、`range_min`、`range_max`。 |

这些旧 Cartographer Lua 配置现已统一迁移到 `src/tools/cartographer_bag_tools/config/`；`nav2_planner_bringup` 中的旧 launch
文件名和启动接口仍然保留，但 `-configuration_directory` 已指向 `cartographer_bag_tools/config`，避免影响
`roboairy/robo_mapping_carto_airy_bag.sh` 等其它工作流。

两个脚本的修改：

```text
Gazebo simple_car:
  /livox/lidar  (PointCloud2, livox_frame, 10 Hz, 3D)
      └─ pointcloud_to_cloud2d（高度切片 0.3~2.0 m，z=0，保留 intensity）
            └─ /cloud_2d  (PointCloud2, 10 Hz, ~2078 pts)
                  └─ Cartographer 2D: num_point_clouds=1, points2 -> /cloud_2d

完整版额外输入：
  FAST-LIO（use_sim_time:=true, rviz:=false）→ lio_interface → sensor_scan_generation
      ├─ /odom (nav_msgs/Odometry) + TF odom→base_footprint     → Cartographer odom 先验
      └─ /livox/imu                                              → Cartographer imu（use_imu_data=true）
单进程版额外输入：
  /livox/imu → Cartographer imu；Cartographer 自己发布 odom→base_footprint + map→odom

旧 pointcloud_to_laserscan → /scan (LaserScan)：仅 rviz:=true 时启动，仅用于 RViz 显示；
它不再连接到 Cartographer。无 rviz 的无头运行时 /scan 话题根本不存在。
```

脚本改动细节：

- 两个脚本都新增 `Cloud2D` tmux 窗口，并在 `Cartographer` 窗口改用新的 `cartographer_mid360_full_launch.py` /
  `cartographer_mid360_single_launch.py`。
- `Cloud2D` 输入使用 Gazebo 原始 `/livox/lidar`（livox_frame，~3446–3492 点/帧），而不是
  `/lidar_frame_pcd`（FAST-LIO 已体素降采样到仅 ~520 点/帧，再按高度过滤只剩 ~240 点/帧）；完整版因此保留约 2078 点/帧。
- 完整版 `mapping.launch.py` 显式传 `use_sim_time:=true rviz:=false`；`get_urdf_launch.py` 显式设置 `gui`/`rviz`。
- 两个脚本都支持 `gazebo_gui:=false rviz:=false teleop:=false`（无头调试）和 `--stop`（调用 `helper/kill_all.sh`），
  默认行为仍为原来的 `gazebo_gui:=true rviz:=true teleop:=true`。
- 每个窗口输出仍 tee 到 `/tmp/carto_mid360_<session>_<窗口>.log`，可用 `tmux attach` 看实时窗口。
  新脚本仍会启动 `killall -9 gzserver gzclient` 清理旧 Gazebo（与旧脚本相同）。

## 3. 验证

**最小能力验证**：用合成 2D `PointCloud2`（x,y,z=0,intensity）发布到 `/test_cloud2d`，启动
`cartographer_node`（`num_point_clouds=1`、`TRAJECTORY_BUILDER_2D`、`points2:=/test_cloud2d`）：
`ros2 node info` 显示订阅 `/test_cloud2d: sensor_msgs/msg/PointCloud2`，日志 `Inserted submap (0,0)`。
说明 2D trajectory builder 确实能消费 `PointCloud2`，不是必须 LaserScan。

**单进程脚本** `2dslam/mapping_carto_mid360_sim_single.sh gazebo_gui:=false rviz:=false teleop:=false`：

- `ros2 topic info /cloud_2d`：`Type: sensor_msgs/msg/PointCloud2, Publisher count:1, Subscription count:1`；
  `ros2 topic info /scan`：`Unknown topic '/scan'`（rviz=false 未启动旧 pc2laser，证明无 LaserScan 输入）。
- Cloud2D 日志：`messages=1, input_points=3446, output_points=2074`；每约 10 s 增加 100 帧（10 Hz）。
- Cartographer 日志：`All sensor data for trajectory 0 is available...`；
  `points2 rate: 10.00 Hz`；`imu rate: ~169 Hz`；`Inserted submap (0, 0)`；
  `/map` 368×353（实际检查时 367×353）、0.05 m/格。

**完整脚本** `2dslam/mapping_carto_mid360_sim.sh gazebo_gui:=false rviz:=false teleop:=false`：

- `ros2 node info /cartographer_node` 的 Subscribers：`/cloud_2d: sensor_msgs/msg/PointCloud2`、
  `/livox/imu: sensor_msgs/msg/Imu`、`/odom: nav_msgs/msg/Odometry`（**没有 `/scan`**）。
- Cartographer 日志：`points2 rate: 10.00 Hz`、`odom rate: 10.00 Hz`、`imu rate: ~175–181 Hz`；
  `Inserted submap (0, 0)`；稳定运行超过 80 秒没有 `Queue waiting for data: (0, points2)`。
- Cloud2D 日志：每帧 `input_points≈3491 → output_points≈2078`，持续到 messages=800；
  `/cloud_2d` 实测约 9.85–10 Hz；输入的是原始 Gazebo `/livox/lidar`。
- 自动/手动前进测试：向 `/cmd_vel.linear.x=0.10` 发布 3 s 后，`/odom` 从约 `(-0.02, 0.012, yaw≈0)`
  变为 `(0.267, 0.033, yaw≈0.14 rad)`，`/map` 宽度随运动增长（367→368→369），原始 `/map`
  OccupancyGrid 有约 5.2 万个有限概率栅格（Cartographer 概率值，不是 0/-1/100 的三值地图），确有建图数据。

测试日志副本与说明在 `cartographer_mid360_cloud2d_test/`；修复前故障日志也在该目录的 `logs_before/`。

## 4. 运行

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2

# 完整链路（FAST-LIO odom + IMU + 2D PointCloud2 -> Cartographer）
bash scripts/2dslam/mapping_carto_mid360_sim.sh

# 单进程（纯 Cartographer，无 FAST-LIO/外部 odom；自发布 odom TF）
bash scripts/2dslam/mapping_carto_mid360_sim_single.sh

# 无头调试
bash scripts/2dslam/mapping_carto_mid360_sim.sh gazebo_gui:=false rviz:=false teleop:=false
# 查看窗口/日志
tmux attach -t mapping_carto       # 完整版
tmux attach -t mapping_simple      # 单进程版
# 停止（helper/kill_all.sh 会清理项目和 ROS 进程）
bash scripts/2dslam/mapping_carto_mid360_sim.sh --stop
```

若调整高度切片，可在 Cloud2D 窗口改用 `pointcloud_to_cloud2d_launch.py min_height:=... max_height:=...`
（默认沿用 `Pointcloud2d_3d.yaml` 的 0.3~2.0 m，相对 `livox_frame`）。

已知非阻塞提示：
- 完整版 `lio_interface` 在 robot_state_publisher 起来前会警告等待 `base_footprint→livox_frame`，几秒后初始化完成；
- 完整版 FAST-LIO 对 Gazebo `PointCloud2` 缺 `time`/`ring` 字段会打印 `Failed to find match for field ...`（它仍能输出
  `/Odometry`/odom，sensor_scan_generation 正常；如果希望消除这段提示需改 FAST-LIO 预处理或让 Gazebo 输出字段，这不是 Cartographer 的问题）；
- Cartographer 启动首帧会打印 `Queue too short for velocity estimation` 或 `Extrapolator not yet initialized`，正常；
- `/map` 是 Cartographer 概率 OccupancyGrid，用 `nav2_map_saver --mode trinary` 直接保存时低概率空闲格（如 33）可能被判为未知，
  与 `2dslam/mapping_carto_2dlidar_sim.sh` 的 `/map_hgvd` 适配同一原因；这是显示/保存阈值问题，不是没有收到点云。
