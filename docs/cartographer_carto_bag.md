# Cartographer 建图 — `2dslam/mapping_carto_2dlidar_bag.sh`

> 传感器标识 `2dlidar`：直接使用 bag 中的二维水平多回波激光数据（`horizontal_laser_2d`）和 IMU，属于二维雷达直接建图；不经过三维点云切层投影。

在 WSL2 Ubuntu 22.04.5 LTS / ROS 2 Humble 中，用安装的 Cartographer（`cartographer_ros`）
对 `D:\dataset\SLAM\cartographer`（WSL：`/mnt/d/dataset/SLAM/cartographer`）的三个 bag 建图。
这是与 `2dslam/mapping_rf2o_2dlidar_bag.sh`（RF2O + slam_toolbox）并列的第二种离线建图入口；两者输出目录完全分开。

## 1. 与 RF2O 版的区别

- **不再需要多回波 → LaserScan 适配器，也不用 RF2O / scan_tf_gate / slam_toolbox。**
  `cartographer_node` 原生订阅 `sensor_msgs/msg/MultiEchoLaserScan`，并直接利用多回波与 IMU。
- 直接复用已安装的 Cartographer 官方 `backpack_2d` 组合（未复制、未修改 Lua/URDF）：
  - `ros2 launch cartographer_ros backpack_2d.launch.py use_sim_time:=true`
    会启动 `robot_state_publisher`、`cartographer_node`、`cartographer_occupancy_grid_node`。
  - `backpack_2d.lua`：`tracking_frame=base_link`、`published_frame=base_link`、
    `provide_odom_frame=true`、`num_multi_echo_laser_scans=1`、
    `num_subdivisions_per_laser_scan=10`、`TRAJECTORY_BUILDER_2D.num_accumulated_range_data=10`，
    默认 `use_imu_data=true`；`echoes` 话题由官方 launch 重映射到 `horizontal_laser_2d`。
  - `backpack_2d.urdf`：`base_link→imu_link` 为单位变换、`base_link→horizontal_laser_link`
    平移 `[0.1007, 0, 0.0558] m`。Cartographer 发布 `map→odom→base_link` TF。
  - 这套官方配置/URDF 正是为 Deutsches Museum backpack（本 bag 的 `imu_link`、
    `horizontal_laser_link` 等 frame）准备的。
- 回放的话题为 **`horizontal_laser_2d` + `imu`**（以及 `--clock`）。官方 2D 配置使用 IMU，
  因此这次不像 RF2O 版只播水平扫描；仍然不播 `vertical_laser_2d`。不使用外部 `/odom`。
- 地图由 Cartographer 自己输出：回放结束后写 `.pbstream`，再离线导出 `.pgm/.yaml`。

## 2. 数据流

```text
ros2 bag play <bag> --clock --topics horizontal_laser_2d imu
  ├─ /clock ─────────────────────────────────────────────► use_sim_time=true（所有节点）
  ├─ /horizontal_laser_2d (MultiEchoLaserScan) ─┐
  └─ /imu (Imu, frame imu_link) ────────────────┤
                                                └─► cartographer_node
        robot_state_publisher (backpack_2d.urdf) ──► /tf_static: base_link→imu_link / horizontal_laser_link
        cartographer_node ─► /submap_list + /scan_matched_points2 + /tf (map→odom→base_link)
        cartographer_occupancy_grid_node ─► /map (OccupancyGrid)
        /map + /scan_matched_points2 + RobotModel + TF ─► RViz（cartographer_bag_carto.rviz）
  回放正常结束：
    /finish_trajectory (trajectory_id=0)
    /write_state → <run_dir>/map.pbstream
    cartographer_pbstream_to_ros_map → <run_dir>/map.pgm + map.yaml
```

## 3. 新增/更新文件

WSL 工作空间 `/home/ros/rosws/LIO_Nav2_ROS2` 内：

| 文件 | 说明 |
|---|---|
| `scripts/2dslam/mapping_carto_2dlidar_bag.sh` | 主启动脚本：校验 bag、tmux 编排 `Cartographer` / `RViz` / `Bag` 三个窗口 |
| `scripts/helper/mapping_carto_2dlidar_bag_play_and_save.sh` | Bag 窗口助手：回放、正常结束后调 Cartographer 服务写 pbstream、离线导图 |
| `src/tools/cartographer_bag_tools/rviz/cartographer_bag_carto.rviz` | 新 RViz 配置：Cartographer `/map`、匹配点云 `/scan_matched_points2`、RobotModel、TF |
| `docs/cartographer_carto_bag.md` | 本文档 |

`cartographer_bag_tools` 仅重新 `colcon build --packages-select cartographer_bag_tools` 以安装新的 RViz 配置；
原有 RF2O 脚本/适配节点/地图结果未改动。`.pbstream`/PGM 的地图导出由安装的 `cartographer_ros` 完成，无需新算法节点。

## 4. 用法

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh b0-2014-07-11-10-58-16
tmux attach -t mapping_carto_bag     # Ctrl-b n/p 切换 Cartographer/RViz/Bag；Ctrl-b d 脱离
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --stop   # 仅关闭本脚本的 tmux 会话
```

主脚本沿用 `key:=value` 风格：

| 参数 | 默认 | 说明 |
|---|---|---|
| 位置参数 / `bag:=` | 必填 | `$DATASET_ROOT` 下的目录名，或 bag 绝对路径 |
| `rate:=` | `1.0` | `ros2 bag play --rate` |
| `rviz:=` | `true` | 是否启动 RViz（无显示可 `false`） |
| `save_map:=` | `true` | 回放退出码为 0 后写 `map.pbstream` 并由 pbstream 导出 `map.pgm/map.yaml`；`false` 时只回放 |
| `delay:=` | `8.0` | 回放前等待节点启动/DDS 发现的时间 [s] |
| `start_offset:=` | 空 | 从 bag 第 N 秒开始（预览调试） |
| `run_dir:=` | `output/cartographer_carto/<bag 名>` | 日志、pbstream、地图、标记目录 |
| `--dry-run` | — | 只打印三个 tmux 窗口将执行的命令 |
| `--stop` | — | `tmux kill-session -t mapping_carto_bag`；不清理其它 ROS 进程/会话 |
| `-h` / `--help` | — | 打印脚本头部说明 |

默认输出（WSL：`/home/ros/rosws/LIO_Nav2_ROS2/output/cartographer_carto/<bag 名>/`）：

```text
map.pbstream                   # Cartographer 原生状态（子图、位姿图、约束等），由 /write_state 保存
map.pgm  map.yaml              # 由 cartographer_pbstream_to_ros_map 从 pbstream 导出的地图（0.05 m/格）
logs/Cartographer.log          # robot_state_publisher + cartographer_node + occupancy_grid_node 的 launch 日志
logs/RViz.log  logs/Bag.log
logs/finish_trajectory.log  logs/write_state.log  logs/pbstream_to_ros_map.log
run_info.txt
playback.exit                  # ros2 bag play 退出码
finish_trajectory.exit         # /finish_trajectory CLI 退出码
write_state.exit               # /write_state CLI 退出码
pbstream_to_map.exit           # cartographer_pbstream_to_ros_map 退出码
```

自动保存步骤（都在 Bag 窗口，回放结束且 `playback.exit=0` 才执行）：

1. 等待 3 s 让最后的消息回调处理完；调用
   `/finish_trajectory`，`{trajectory_id: 0}`，并要求响应 `StatusResponse(code=0, ...)`。
2. 调用 `/write_state`，`{filename: '<run_dir>/map.pbstream', include_unfinished_submaps: true}`，
   要求响应 `code=0` 且文件非空。
3. 执行 `ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename <map.pbstream>
   -map_filestem <run_dir>/map -resolution 0.05`。该工具会把 pbstream 的灰度概率地图写成 PGM/YAML。
4. 把 `map.yaml` 的 `image:` 由导出时的 WSL 绝对路径规范为相对 `map.pgm`，使 run_dir 可搬移。

`map.pgm` 是 Cartographer 导出的 **灰度概率地图**（0 黑=占据、128 中灰=未知、255 白=空闲，中间值表示占据概率），
不是 slam_toolbox/map_saver 的三值 PGM（0/205/254）。`map.yaml` 的 `occupied_thresh=0.65`、`free_thresh=0.196`
可用于 map_server；下表的占据/空闲/未知百分比按 YAML 阈值对灰度值分类：
`p_occ = (255 - pixel)/255`，`p_occ > occupied_thresh` 记为占据，`p_occ < free_thresh` 记为空闲，其余为未知。

## 5. 实际运行与验证

依次运行（每轮一个 `mapping_carto_bag` tmux 会话，`rate:=1.0 rviz:=true save_map:=true delay:=8.0`）：

| 数据集 | playback | finish_trajectory | write_state | pbstream_to_map | pbstream 大小 | 地图 PGM 像素（宽×高） | 地图范围 | 占据 / 空闲 / 未知 | 子图数 |
|---|---:|---:|---:|---:|---:|---|---|---|---:|
| b0-2014-07-11-10-58-16 | 0 | 0 | 0 | 0 | 6,304,144 B | 1331×1669 | 66.5 m × 83.5 m | 0.761% / 19.180% / 80.059% | 30 |
| b0-2014-07-21-12-42-53 | 0 | 0 | 0 | 0 | 9,836,015 B | 1764×1150 | 88.2 m × 57.5 m | 0.949% / 21.654% / 77.397% | 47 |
| b2-2016-04-27-12-31-41 | 0 | 0 | 0 | 0 | 37,893,219 B | 3378×2798 | 168.9 m × 139.9 m | 0.792% / 20.597% / 78.610% | 180 |

第一轮运行中在线查询的核对结果：

- `/cartographer_node` 订阅：`/horizontal_laser_2d: sensor_msgs/msg/MultiEchoLaserScan`、`/imu: sensor_msgs/msg/Imu`、`/clock`；
  发布：`/map`（`cartographer_occupancy_grid_node`，`nav_msgs/msg/OccupancyGrid`，QoS reliable + transient_local）、
  `/scan_matched_points2`（`sensor_msgs/msg/PointCloud2`）、`/submap_list`、`/tf` 等。
- 实测 `/horizontal_laser_2d` 约 36 Hz、`/imu` 约 197 Hz、`/map` 约 0.92 Hz（occupancy_grid_node 周期 1 s）；
  Cartographer 内部日志显示 `echoes rate ~360 Hz`（每帧多回波被细分为 10 次子扫描）和 `imu rate ~197 Hz`。
- `tf2_echo map base_link` 给出带 bag 采集时间的 `map→...→base_link` 位姿；`base_link→horizontal_laser_link`
  为 `[0.101, 0, 0.056]` 的官方 URDF 静态变换；无需外部 odom。
- Cartographer 日志显示 `All sensor data for trajectory 0 is available ...`、`Inserted submap (0, i)`、
  `constraint_builder_2d` 得到大量回环约束并完成轨迹 `Finishing trajectory with ID '0'`；没有 map/TF/致命错误。
- 三轮 `--stop` 后 `ros2 node list --no-daemon` 为空、无残留 cartographer/rviz/robot_state_publisher 进程。

## 6. 地图质量与说明

- `b0-2014-07-11-10-58-16`：1331×1669，展厅长廊、房间和圆形展台清晰、墙面锐利，整体无重影；
  相比之前 RF2O + slam_toolbox 同 bag 的结果（1144×1559）边界更干净。
- `b0-2014-07-21-12-42-53`：主体结构清晰、墙面锐利，圆形展台与长廊连贯；右上角等局部仍有少量由
  动态物体/玻璃反射造成的长条 ray 痕迹，整体明显比 RF2O 版同 bag 的灰色重影更干净。
- `b2-2016-04-27-12-31-41`：168.9 m × 139.9 m，整体清晰、墙面锐利，多个展翼与圆形展台结构连贯，
  没有 RF2O 版同 bag 那种大面积重影/墙线叠加；仅底部等局部仍有少量动态物体或反射的射线痕迹。
  这是 Cartographer 原生后端相对 RF2O + slam_toolbox 的最明显改进。
- 预览 `cartographer_carto_results/<bag>/map_preview.png` 是按 YAML 阈值对原始灰度 PGM 渲染：
  黑=占据、白=空闲、灰=未知。原始 `map.pgm`/`map.yaml`/`map.pbstream` 保持 Cartographer 原生输出，未重绘。
- 使用 Cartographer 官方默认 `backpack_2d` 参数（没有按单个数据集调参）；与 RF2O 版的占据/空闲像素占比
  不可直接比较（算法不同，PGM 编码和阈值分类也不同）。
- 已知提示：启动时 `/clock` 从 0 跳到 bag 时间会出现一次 `Detected jump back in time`；RViz 在本 WSLg
  软件 OpenGL 驱动下会有一条 GLSL link 提示，但进程正常、`/map` 与导出的地图正常。第二轮 Cartographer
  日志另有一次 `range_data_collator.cc:82] Dropped 41 earlier points` 的小提示（第一/三轮没有），
  三轮 `cartographer_node` 均无 ERROR/FATAL，地图导出正常；Cartographer 这里没有 slam_toolbox 的 Ceres 线程数提示。
- 地图由回放结束后从 `.pbstream` 离线导出，不依赖 `/map` 话题的最后一帧是否已经发出。
  `.pbstream` 是完整 SLAM 状态，可用于后续加载/定位或再次用 `cartographer_pbstream_to_ros_map` 导出。
