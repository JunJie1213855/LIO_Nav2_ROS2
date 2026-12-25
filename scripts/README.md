# scripts 脚本功能与用法

本目录是 `LIO_Nav2_ROS2` 的可运行脚本入口。当前共 **33** 个脚本，按用途分成五个目录：

```text
scripts/
├── 2dslam/      13 个：2D 建图、导航、探索、2D bag
├── 3dslam/       3 个：三维建图/探索全链路、SCAN-Planner、GroundSeg
├── helper/       8 个：清理、bag 助手、地图/点云/TF 工具
├── build/        2 个：编译脚本
└── roboairy/     7 个：RoboSense Airy 数据集/rosbag 流程
```

> 本文档按实际脚本内容编写；14 个以 `*_sim.sh` 结尾的脚本都附有对应的 Mermaid 数据流程图。
> 其中 `3dslam/mapping_mid360_sim.sh` 默认使用 MID360 实机 driver，可用 `sim:=true` 切换 Gazebo 联调。
> 运行环境：WSL2 Ubuntu 22.04 + ROS 2 Humble，工作空间 `/home/ros/rosws/LIO_Nav2_ROS2`。

## 目录

- [1. 通用约定](#1-通用约定)
- [2. scripts/2dslam](#2-scripts2dslam)
- [3. scripts/3dslam](#3-scripts3dslam)
- [4. scripts/helper](#4-scriptshelper)
- [5. scripts/build](#5-scriptsbuild)
- [6. scripts/roboairy](#6-scriptsroboairy)

---

## 1. 通用约定

### 1.1 从工作空间根目录运行

所有命令都从工作空间根目录执行，脚本内部会自己定位仓库根目录并 source `/opt/ros/humble/setup.bash` 和 `install/setup.bash`：

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/<分类>/<脚本名>.sh [参数...]
```

### 1.2 tmux 与停止

- 仿真和 bag 主脚本用 tmux 开多个窗口，启动结束会打印会话名，例如 `tmux attach -t mapping_carto`。  
  在 tmux 中：`Ctrl-b n/p` 切窗口，`Ctrl-b d` 脱离，节点继续运行。
- 最常用的统一停止命令：
  ```bash
  bash scripts/helper/kill_all.sh            # 自动检测并清理
  bash scripts/helper/kill_all.sh --dry-run  # 只预览，不杀
  bash scripts/helper/kill_all.sh -f         # 强制清理
  ```
- 部分主脚本支持 `--stop`（会调用 `kill_all.sh`，是**全局**清理，不只关闭自己）：  
  `mapping_carto_2dlidar_sim.sh`、`mapping_rf2o_2dlidar_sim.sh`、`mapping_carto_mid360_sim.sh`、`nav2_rf2o_2dlidar_sim.sh`；两个 2D bag 脚本的 `--stop` **只关闭自己的 tmux 会话**。
- 其余仿真脚本没有 `--stop`，用 `bash scripts/helper/kill_all.sh` 或在打印的 tmux 会话里 `tmux kill-session -t <会话名>` 停止。

> **只跑一个仿真。** 多数脚本启动时会 `killall gzserver gzclient` 并清理自己的 tmux 会话；`mapping_mid360_sim.sh`、`mapping_hgvd_mid360_sim.sh`、`nav2_scan_seg_mid360_sim.sh` 还共用 `mapping_sim` 会话，同时启动会互相覆盖。

### 1.3 命名与参数风格

- `2dlidar`：二维单线激光雷达，直接使用 `LaserScan` / `MultiEchoLaserScan`，**不做三维点云切层投影**。
- `mid360`：三维 MID360 点云；Cartographer 版本会经过高度切片并压平为二维 `PointCloud2`，再送入 Cartographer 2D。
- `airy`：RoboSense Airy 三维激光雷达数据集 / rosbag。
- `carto` = Cartographer，`rf2o` = RF2O 激光里程计，`kiss`/`nav2_mid360` = KISS-Matcher 重定位，`scan`/`scan_seg` = SCAN-Planner / 加地面分割。
- 参数风格 `key:=value`；不同脚本支持的 key 见每节。`--dry-run` 仅在对应脚本中支持，它只打印命令，不启动节点。

### 1.4 常用输入输出

- 2D 仿真雷达：Gazebo → `/scan_raw`（LaserScan）；里程计 `/odom_sim` 或 RF2O `/odom`。
- MID360 仿真：Gazebo/`get_urdf`（默认 `simple_car`）→ `/livox/lidar`（3D `PointCloud2`）+ `/livox/imu`。
- 统一的二维栅格地图 topic：`/map`；供 HGVD 的阈值归一化地图：`/map_hgvd`（仅 Cartographer 原始概率值链路需要）。
- 保存地图：`save_map.sh`（当前 `/map`）；保存 FAST-LIO 点云：`save_pcd.sh`（需 FAST-LIO 正在运行）。
- Cartographer 的 7 个工作空间 Lua 配置统一在 `src/tools/cartographer_bag_tools/config/`；旧名 launch (`nav2_planner_bringup/launch/cartographer_*_launch.py`) 已改为从该包安装的 `config/` 读取。

---

## 2. scripts/2dslam

本目录的 13 个脚本：11 个 Gazebo 仿真 + 2 个 2D LiDAR bag 回放。  
`2dlidar` 脚本是直接二维建图；带 `mid360` 的脚本是三维雷达切层投影成二维。

### 2.1 `mapping_carto_2dlidar_sim.sh` — 2D 单线雷达 Cartographer 建图

**功能**：Gazebo 2D 单线雷达直接做 Cartographer 2D 在线建图，可选 Nav2 移动执行与 HGVD 自主探索。Cartographer 直接消费 `/scan_raw (LaserScan)` + `/imu`，并用 `/odom_sim` 作为轮速先验，不经过 RF2O，也不做 3D→2D 投影。

**用法**：

```bash
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh
# 无头 / 只建图不探索 / 换世界 / 预览
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh gazebo_gui:=false rviz:=false hgvd:=false navigation_enabled:=false
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh world:=office_cpr
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh world_path:=/abs/path/to/world.world
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --dry-run
bash scripts/2dslam/mapping_carto_2dlidar_sim.sh --stop
```

**参数**：默认 `world=office_cpr`、`gazebo_gui=false`、`rviz=true`、`hgvd=true`、`navigation_enabled=true`、`return_to_start=true`、`goal_xy_tolerance=0.05`；还支持 `spawn_x/y/z/yaw`、`hgvd_params_file:=/path`。`--dry-run` 只打印窗口命令，`--stop` 调用统一清理。

**tmux 会话**：`mapping_carto_sim`

**流程图**：

```mermaid
flowchart LR
    G["Gazebo 2D 单线 LiDAR 小车"] --> S["/scan_raw<br/>LaserScan"]
    G --> I["/imu"]
    G --> O["/odom_sim"]
    S --> C["cartographer_node<br/>use_odometry=true"]
    I --> C
    O --> C
    C --> OG["cartographer_occupancy_grid_node"] --> MAP["/map<br/>Cartographer 概率值"]
    C --> TF["TF map→odom→base_footprint"]
    MAP --> TH["occupancy_grid_threshold_node"] --> MH["/map_hgvd"]
    S --> ST["ScanTF"] --> SCAN["/scan"]
    MAP --> NAV["Nav2 online"]
    TF --> NAV
    O --> BR["tf_to_odom.py"] --> OD["/odom<br/>Nav2 用"]
    OD --> NAV
    MH --> H["HGVD Explorer<br/>可选 hgvd:=true"]
    TF --> H
    H -->|navigate_to_pose| NAV
    NAV --> CMD["/cmd_vel_nav → velocity_smoother → /cmd_vel"] --> G
```

> `/scan_raw` 直接喂 Cartographer；`/scan` 是 `ScanTF` 等 TF 后生成的中间 topic，用于 Nav2 代价地图/RViz/HGVD 观测，不喂 Cartographer。

### 2.2 `mapping_rf2o_2dlidar_sim.sh` — 2D 单线雷达 RF2O + slam_toolbox

**功能**：用 RF2O 从 2D 激光扫出里程计，再由 slam_toolbox 做在线建图，并可选 Nav2 + HGVD 探索。与上一脚本的区别是：Cartographer 换成 RF2O + slam_toolbox。

**用法**：

```bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh gazebo_gui:=false rviz:=false hgvd:=false navigation_enabled:=false
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh --dry-run
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh --stop
```

**参数**：与 `mapping_carto_2dlidar_sim.sh` 的 `world/world_path/spawn_*/rviz/gazebo_gui/hgvd/navigation_enabled/return_to_start/goal_xy_tolerance/hgvd_params_file/--dry-run/--stop` 一致。

**tmux 会话**：`mapping_rf2o`

**流程图**：

```mermaid
flowchart LR
    G["Gazebo 2D 单线 LiDAR 小车"] --> S["/scan_raw"]
    S --> R["RF2O<br/>rf2o_laser_odometry_node"]
    R --> O["/odom + TF odom→base_footprint"]
    S --> ST["ScanTF"] --> SCAN["/scan"]
    O --> SLAM["slam_toolbox online_async"]
    SCAN --> SLAM
    SLAM --> MAP["/map"] --> NAV["Nav2 online"]
    SLAM --> MT["TF map→odom"]
    MT --> NAV
    O --> NAV
    MAP --> H["HGVD Explorer<br/>可选"]
    MT --> H
    H -->|navigate_to_pose| NAV
    NAV --> CMD["/cmd_vel_nav → velocity_smoother → /cmd_vel"] --> G
```

### 2.3 `mapping_mid360_sim.sh` — MID360 + 可选 LIO + SLAM Toolbox

**功能**：MID360 三维雷达的旧版 LIO + SLAM Toolbox 建图流程（不是 Cartographer）。Gazebo 默认 `simple_car`；选择 FAST-LIO / Point-LIO / Super-LIO 提供里程计，3D 点云经 `pointcloud_to_laserscan` 变 `/scan` 给 slam_toolbox，同时启动 Nav2。

**用法**：

```bash
bash scripts/2dslam/mapping_mid360_sim.sh 0   # 0=FAST-LIO（默认）
bash scripts/2dslam/mapping_mid360_sim.sh 1   # 1=Point-LIO
bash scripts/2dslam/mapping_mid360_sim.sh 2   # 2=Super-LIO
```

**tmux 会话**：`mapping_sim`。无 `--stop` 参数，停止用 `bash scripts/helper/kill_all.sh`。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> L["/livox/lidar + /livox/imu"]
    L --> LIO["FAST-LIO / Point-LIO / Super-LIO<br/>参数 0 / 1 / 2"]
    LIO --> IF["lio_interface<br/>→ /registered_scan, /registered_odometry"]
    IF --> SS["sensor_scan_generation<br/>→ /odom + TF odom→base_footprint"]
    IF --> PC["pointcloud_to_laserscan"] --> SCAN["/scan"]
    SS --> SLAM["slam_toolbox online_async"]
    SCAN --> SLAM
    SLAM --> MAP["/map + TF map→odom"]
    MAP --> NAV["Nav2 my_nav2_launch.py"]
    MAP --> RV["RViz nav2.rviz"]
    LIO --> RV
    NAV --> CMD["/cmd_vel"] --> G
```

### 2.4 `mapping_hgvd_mid360_sim.sh` — MID360 + LIO + SLAM Toolbox + HGVD 自主探索

**功能**：在 `mapping_mid360_sim.sh` 的 LIO+slam_toolbox+Nav2 基础上，等待 Nav2 全部激活后启动 HGVD Explorer；HGVD 读取 `/map` 和 TF，向 Nav2 派发探索目标，不直接发 `/cmd_vel`。三个 LIO 选项和 `mapping_mid360_sim.sh` 相同。

**用法**：

```bash
bash scripts/2dslam/mapping_hgvd_mid360_sim.sh              # FAST-LIO + 默认 HGVD 参数
bash scripts/2dslam/mapping_hgvd_mid360_sim.sh 1            # Point-LIO
bash scripts/2dslam/mapping_hgvd_mid360_sim.sh 0 80         # 第二个参数：临时覆盖 min_unknown_region_cells
```

**配置**：`src/planning/exploration/hgvd-exploration/config/hgvd_lio_sim.yaml`。**tmux 会话**：`mapping_sim`（与 `mapping_mid360_sim.sh`、`nav2_scan_seg_mid360_sim.sh` 共用，别同时跑）。停止用统一清理脚本。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> L["/livox/lidar + /livox/imu"]
    L --> LIO["FAST-LIO / Point-LIO / Super-LIO"]
    LIO --> IF["lio_interface"] --> SS["sensor_scan_generation<br/>/odom + TF odom→base_footprint"]
    IF --> PC["pointcloud_to_laserscan"] --> SCAN["/scan"]
    SS --> SLAM["slam_toolbox online_async"]
    SCAN --> SLAM
    SLAM --> MAP["/map + TF map→odom"]
    MAP --> NAV["Nav2 online<br/>nav2_2d_exploration_params.yaml"]
    SS --> NAV
    MAP --> H["HGVD Explorer<br/>等 Nav2 is_active 后启动"]
    H -->|navigate_to_pose| NAV
    NAV --> CMD["/cmd_vel_nav → velocity_smoother → /cmd_vel"] --> G
```

### 2.5 `mapping_carto_mid360_sim.sh` — MID360 三维点云切层投影 + FAST-LIO 位姿先验 Cartographer

**功能**：MID360 原始 3D `/livox/lidar` 经 `pointcloud_to_cloud2d` 保留 0.3–2.0 m 高度切片、压平 `z=0`、保留 `intensity`，输出 `/cloud_2d (PointCloud2)`；Cartographer 2D 使用 `num_point_clouds=1`、`points2:=/cloud_2d`，并用 `use_odometry=true` 消费 FAST-LIO 派生 `/odom` 作为位姿先验。**不是 LaserScan 输入**：`/scan` 只在 `rviz:=true` 时由旧 `pc2laser` 生成给 RViz 显示。

**用法**：

```bash
bash scripts/2dslam/mapping_carto_mid360_sim.sh
bash scripts/2dslam/mapping_carto_mid360_sim.sh gazebo_gui:=false rviz:=false teleop:=false   # 无头
bash scripts/2dslam/mapping_carto_mid360_sim.sh --stop
```

**参数**：`gazebo_gui:=true|false`、`rviz:=true|false`、`teleop:=true|false`（默认都为 true）；`rviz:=false` 时连 `/scan` (LaserScan) 都不会启动。

**tmux 会话**：`mapping_carto`（日志 tee 到 `/tmp/carto_mid360_mapping_carto_*.log`）。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> LID["/livox/lidar<br/>3D PointCloud2 10 Hz"]
    G --> IMU["/livox/imu"]
    LID --> P2D["pointcloud_to_cloud2d<br/>高度 0.3–2.0 m 切片<br/>z=0，保留 intensity"]
    P2D --> CLOUD["/cloud_2d<br/>2D PointCloud2 ≈2078 点/帧"]
    LID --> FL["FAST-LIO<br/>use_sim_time:=true"]
    IMU --> FL
    FL --> IF["lio_interface"] --> SS["sensor_scan_generation"]
    SS --> ODOM["/odom + TF odom→base_footprint"]
    IF --> PCL["pointcloud_to_laserscan<br/>仅 rviz:=true 时"]
    SS --> PCL
    PCL --> SCAN["/scan<br/>只给 RViz，不输入 Cartographer"]
    CLOUD --> CARTO["cartographer_node<br/>num_point_clouds=1<br/>points2:=/cloud_2d<br/>use_odometry=true"]
    IMU --> CARTO
    ODOM --> CARTO
    CARTO --> OG["cartographer_occupancy_grid_node"] --> MAP["/map<br/>+ TF map→odom"]
```

> 输入高度窗口默认 0.3–2.0 m，由 `pointcloud_to_cloud2d_launch.py` 的 `min_height/max_height` 控制。完整验证与调参说明见 `../docs/cartographer_mid360_cloud2d.md`。

### 2.6 `nav2_carto_2dlidar_sim.sh` — 2D 单线雷达 Cartographer + Nav2

**功能**：2D 单线雷达小车在线 Cartographer 2D SLAM + Nav2 导航，不需要先验地图。RViz 里用 `2D Goal Pose` 点目标。

**用法**：

```bash
bash scripts/2dslam/nav2_carto_2dlidar_sim.sh            # 默认参数 WORLD=indoor_2d
bash scripts/2dslam/nav2_carto_2dlidar_sim.sh rf2o_2d    # 第一个参数是 get_urdf/worlds 下的世界名
```

> 注意：当前仓库 `src/simulation/get_urdf/worlds/` 中没有 `indoor_2d.world`，默认值直接运行可能找不到世界文件；请传一个实际存在的世界名（如 `rf2o_2d`、`house`）或先补齐该世界文件。

**tmux 会话**：`nav2_2d`。无 `--dry-run/--stop`；停止用 `bash scripts/helper/kill_all.sh`。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo diff_robot_2d<br/>WORLD.world"] --> I["/scan + /imu + /odom"]
    I --> C["Cartographer 2D<br/>cartographer_2d_launch.py"]
    C --> MAP["/map + TF map→odom"]
    MAP --> NAV["Nav2 online"]
    NAV --> CMD["/cmd_vel → Gazebo"] --> G
```

### 2.7 `nav2_carto_mid360_sim.sh` — MID360 + FAST-LIO + Cartographer 纯定位 + Nav2

**功能**：MID360 的 3D `/livox/lidar` 经 LIO 和 `pointcloud_to_laserscan` 得到 `/scan`，Cartographer 加载 `map.pbstream` 做纯定位（不建图），发布 `map→odom`，然后 Nav2 导航。与 `nav2_mid360_sim.sh` 的区别是用 Cartographer 纯定位替代 KISS-Matcher 重定位。

**用法**：

```bash
bash scripts/2dslam/nav2_carto_mid360_sim.sh
```

**前置条件**：`src/bringup/nav2_planner_bringup/map/map.pbstream` 已存在，且 Nav2 `map_server` 加载的 `.pgm/.yaml` 与之对应；定位稳定后在 RViz 用 `2D Pose Estimate` 给初值，再发 `Nav2 Goal`。**tmux 会话**：`nav2_carto`。停止用统一清理脚本。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> L["/livox/lidar + /livox/imu"]
    L --> FL["FAST-LIO"] --> IF["lio_interface"] --> SS["sensor_scan_generation<br/>/odom + TF odom→base_footprint"]
    IF --> PC["pointcloud_to_laserscan"] --> SCAN["/scan"]
    SS --> PC
    PB["map.pbstream"] --> CL["Cartographer 纯定位<br/>cartographer_localization_launch.py"]
    SCAN --> CL
    G --> IMU["/livox/imu"] --> CL
    SS --> CL
    CL --> MT["TF map→odom"]
    PGM["对应 map.pgm + map.yaml"] --> NAV["Nav2 my_nav2_launch.py"]
    MT --> NAV
    SS --> NAV
    NAV --> CMD["/cmd_vel"] --> G
```

### 2.8 `nav2_mid360_sim.sh` — MID360 + FAST-LIO + KISS-Matcher/GICP + Nav2

**功能**：先验 3D PCD 地图 + KISS-Matcher/GICP 重定位，再启动 Nav2 导航。FAST-LIO 提供 `/odom`；`pc2laser` 生成 `/scan` 供导航/RViz。脚本自身的 RViz 窗口已注释，需要时另行启动 RViz。

**用法**：

```bash
bash scripts/2dslam/nav2_mid360_sim.sh
```

**前置条件**：已保存 `.pgm/.yaml` 与 `dense_map.pcd`，且 `my_nav2_launch.py`、KISS-Matcher launch 中路径已配置；在 RViz 用 `2D Pose Estimate` 或 `Nav2 Goal`。**tmux 会话**：`nav2_sim`。停止用统一清理脚本。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> L["/livox/lidar + /livox/imu"]
    L --> FL["FAST-LIO"] --> IF["lio_interface"] --> SS["sensor_scan_generation"]
    IF --> PC["pointcloud_to_laserscan"] --> SCAN["/scan"]
    SS --> PC
    IF --> KISS["KISS+GICP 重定位<br/>global_kiss_matcher_relocalization_launch.py"]
    PCD["先验 dense_map.pcd"] --> KISS
    KISS --> MT["TF map→odom"]
    PGM["先验 map.pgm + map.yaml"] --> NAV["Nav2 my_nav2_launch.py"]
    MT --> NAV
    SCAN --> NAV
    SS --> NAV
    NAV --> CMD["/cmd_vel"] --> G
```

### 2.9 `nav2_rf2o_2dlidar_sim.sh` — 2D 单线雷达 RF2O + AMCL + Nav2

**功能**：RF2O 提供连续里程计，AMCL 在先验地图中重定位，Nav2 导航；不启动 slam_toolbox 或 HGVD。使用 `map_scene_4.world` 和 `diff_robot_2d_laser_odom` 小车。

**用法**（`map:=` 必填，路径必须是存在的 YAML）：

```bash
bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh map:=/abs/path/map.yaml
bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh map:=/abs/path/map.yaml gazebo_gui:=false rviz:=false
bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh --dry-run map:=/abs/path/map.yaml
bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh --stop
```

**参数**：`map:=`（必填）、`world_path:=`（默认 `get_urdf/worlds/map_scene_4.world`）、`gazebo_gui:=true`、`rviz:=true`、`goal_xy_tolerance:=0.05`、`--dry-run`、`--stop`。

**tmux 会话**：`nav_rf2o`。启动后先在 RViz 用 `2D Pose Estimate` 给初值，再点 `Nav2 Goal`。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo diff_robot_2d_laser_odom"] --> S["/scan_raw"]
    S --> R["RF2O"] --> O["/odom + TF odom→base_footprint"]
    S --> ST["ScanTF"] --> SCAN["/scan"]
    MAP["map:= 的 map.yaml"] --> LOC["map_server + AMCL<br/>nav2_bringup localization_launch.py"]
    SCAN --> LOC
    O --> LOC
    LOC --> MT["TF map→odom"]
    LOC --> M["/map"]
    MT --> NAV["Nav2 online"]
    M --> NAV
    O --> NAV
    NAV --> CMD["/cmd_vel_nav → velocity_smoother → /cmd_vel"] --> G
```

### 2.10 `exploration_far_mid360_sim.sh` — MID360 + FAST-LIO + FAR Planner

**功能**：Gazebo + FAST-LIO + FAR Planner（可见图全局规划）+ far_local_planner(VFH) 局部控制，做目标点导航/探索。与其它自动探索脚本不同，这里需要你在 RViz 里按 `Goalpoint` 设置目标。

**用法**：

```bash
bash scripts/2dslam/exploration_far_mid360_sim.sh
# 然后在 RViz 中点击 Goalpoint 再点地图目标点；FAR 输出 /way_point → VFH → /cmd_vel
```

**环境**：脚本把 `/home/ros/dataset/gazebo_models_worlds_collection/models` 加进 `GAZEBO_MODEL_PATH`（默认室内世界的 model:// 依赖）；该数据集不存在时 Gazebo 可能加载失败。**tmux 会话**：`far_gz`。停止用统一清理脚本。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> FL["FAST-LIO<br/>mid360.yaml, dense publish"]
    FL --> IF["lio_interface"] --> SS["sensor_scan_generation"]
    SS --> FAR["FAR Planner<br/>far_planner_lio.launch.py"]
    SS --> RV["RViz Goalpoint"]
    RV -->|目标点| FAR
    FAR -->|/way_point| VFH["far_local_planner<br/>VFH"]
    VFH -->|/cmd_vel| G
```

### 2.11 `exploration_hgvd_2dlidar_sim.sh` — 2D 单线雷达 + RF2O/SRF + slam_toolbox + HGVD 探索

**功能**：前台直接 `exec ros2 launch nav2_planner_bringup exploration_2d_launch.py`，不创建 tmux 会话。`estimator` 可选 `srf`（默认）或 `rf2o`；自动启动 Gazebo 2D 小车、激光里程计、slam_toolbox、Nav2 与 HGVD Explorer。

**用法**：

```bash
bash scripts/2dslam/exploration_hgvd_2dlidar_sim.sh                    # 默认 srf
bash scripts/2dslam/exploration_hgvd_2dlidar_sim.sh rf2o              # 改用 RF2O
bash scripts/2dslam/exploration_hgvd_2dlidar_sim.sh srf gazebo_gui:=false rviz:=false
# 后面的参数会透传给 exploration_2d_launch.py（world_path/gazebo_gui/rviz/navigation_enabled/return_to_start）
```

**停止**：前台运行，`Ctrl+C` 停止。  
**流程图**：

```mermaid
flowchart LR
    G["Gazebo diff_robot_2d_laser_odom"] --> S["/scan_raw"]
    S --> EST["SRF（默认）或 RF2O"]
    EST --> O["/odom + TF odom→base_footprint"]
    S --> ST["ScanTF"] --> SCAN["/scan"]
    SCAN --> SLAM["slam_toolbox online_async"]
    O --> SLAM
    SLAM --> MAP["/map"]
    SLAM --> MT["TF map→odom"]
    MAP --> NAV["Nav2 online"]
    MT --> NAV
    MAP --> H["HGVD Explorer"]
    MT --> H
    H -->|navigate_to_pose| NAV
    O --> NAV
    NAV --> CMD["/cmd_vel_nav → velocity_smoother → /cmd_vel"] --> G
```

### 2.12 2D LiDAR bag 回放

这两个脚本都是 **2dlidar 直接 2D 建图**，不启动 Gazebo；`--stop` 只关闭自己的 tmux 会话，`-h/--help` 打印帮助，`--dry-run` 只打印命令。bag 默认位于 `/mnt/d/dataset/SLAM/cartographer`，可传 bag 名或绝对路径。

#### `mapping_carto_2dlidar_bag.sh`

**功能**：使用 Cartographer 官方 `backpack_2d.lua`，原生订阅 `horizontal_laser_2d`（`MultiEchoLaserScan`）+ `/imu` + `/clock`；不使用外部 odom。回放结束后自动调用 `/finish_trajectory`、`/write_state` 得到 `map.pbstream`，再导出 `map.pgm/map.yaml`。

**用法**：

```bash
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh b0-2014-07-11-10-58-16
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh /abs/path/to/bag rate:=0.5 rviz:=false save_map:=true
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --help
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --dry-run b0-2014-07-11-10-58-16
bash scripts/2dslam/mapping_carto_2dlidar_bag.sh --stop
```

**选项**：`rate:=1.0`、`rviz:=true`、`save_map:=true`、`delay:=8.0`、`start_offset:=N`（从第 N 秒开始）、`run_dir:=<path>`（默认 `output/cartographer_carto/<bag 名>`）。**tmux 会话**：`mapping_carto_bag`。主要输出：`<run_dir>/map.pbstream`、`map.pgm`、`map.yaml`、`logs/`。助手脚本是 `helper/mapping_carto_2dlidar_bag_play_and_save.sh`。

#### `mapping_rf2o_2dlidar_bag.sh`

**功能**：bag 的 `horizontal_laser_2d` 经 `multi_echo_to_laser_scan` 转 `/scan_raw`；RF2O 产生里程计，ScanTF 生成 `/scan`，slam_toolbox 建图；回放结束后 `save_map` 用 `map_saver_cli` 保存地图。不启动 Gazebo/Nav2/HGVD。

**用法**：

```bash
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh b0-2014-07-11-10-58-16
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh /abs/path/to/bag rate:=1.0 rviz:=false save_map:=true echo_index:=0
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --help
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --stop
```

**选项**：`rate:=1.0`、`rviz:=true`、`save_map:=true`、`echo_index:=0`（取 MultiEcho 的哪一回波）、`delay:=8.0`、`start_offset:=N`、`run_dir:=<path>`（默认 `output/cartographer_bag/<bag 名>`）。**tmux 会话**：`mapping_rf2o_bag`。助手脚本是 `helper/mapping_rf2o_2dlidar_bag_play_and_save.sh`。

---

## 3. scripts/3dslam

这三个是 **3D 建图、探索与导航**流程。`mapping_mid360_sim.sh` 是 driver/Gazebo + FAST-LIO + TARE + FAR + SCAN-Planner 的完整链路（默认实机驱动，`sim:=true` 切 Gazebo）；`nav2_scan_mid360_sim.sh` / `nav2_scan_seg_mid360_sim.sh` 是 Gazebo 仿真 + 自选 LIO + SCAN-Planner（`0=FAST-LIO（默认）、1=Point-LIO、2=Super-LIO`）。都不是 Cartographer 2D 建图。

### 3.1 `nav2_scan_mid360_sim.sh` — MID360 + LIO + SCAN-Planner

**功能**：Gazebo MID360 点云经 `ign_sim_pointcloud_tool`（CloudConvert，补 `ring/time` 字段）转 `/velodyne_points`，由 LIO → `lio_interface` → `sensor_scan_generation`，再给 SCAN-Planner（`controller_type=car`、`cloud_is_world=true`）与 SP-RViz。脚本等待 `/clock` 和 `/odom` 首条消息后才继续启动。

**用法**：

```bash
bash scripts/3dslam/nav2_scan_mid360_sim.sh        # FAST-LIO
bash scripts/3dslam/nav2_scan_mid360_sim.sh 1      # Point-LIO
bash scripts/3dslam/nav2_scan_mid360_sim.sh 2      # Super-LIO
bash scripts/3dslam/nav2_scan_mid360_sim.sh 0 --dry-run
```

**操作**：切到 SP-RViz，用 `2D Goal Pose` 点目标（odom 坐标系）。**tmux 会话**：`.`（脚本如此设置；`tmux attach -t .` 或统一用 `bash scripts/helper/kill_all.sh`）。它没有 `--stop`，支持 `-h/--help`。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> CC["CloudConvert<br/>ign_sim_pointcloud_tool<br/>补 ring/time → /velodyne_points"]
    CC --> LIO["FAST-LIO / Point-LIO / Super-LIO"]
    LIO --> IF["lio_interface"] --> SS["sensor_scan_generation<br/>/odom + TF odom→base_footprint"]
    SS --> SCAN["SCAN-Planner<br/>scan_planner_lio_launch.py<br/>controller_type=car"]
    SCAN --> CMD["/cmd_vel"] --> G
    SCAN --> RV["SP-RViz<br/>2D Goal Pose"]
    SS --> RV
```

### 3.2 `nav2_scan_seg_mid360_sim.sh` — MID360 + LIO + GroundSeg + SCAN-Planner

**功能**：在 `nav2_scan_mid360_sim.sh` 的链路上增加 GroundSeg：用 `/registered_scan` + `/odom` 做世界系地面分割，输出 `/ground_seg/odom`、`/ground_cloud`、`/no_ground_cloud`；SCAN-Planner 使用配对后的 `/ground_seg/odom` 与世界系 `/no_ground_cloud`，不再在规划器里投影。FAST-LIO 使用 `dense_publish_en:=true` 保留更多点给地面分割。

**用法**：

```bash
bash scripts/3dslam/nav2_scan_seg_mid360_sim.sh      # 默认 FAST-LIO
bash scripts/3dslam/nav2_scan_seg_mid360_sim.sh 1    # Point-LIO
bash scripts/3dslam/nav2_scan_seg_mid360_sim.sh 2    # Super-LIO
```

**操作**：切到 SP-RViz，用 `2D Goal Pose` 点目标开始探索。**tmux 会话**：`mapping_sim`（与 `mapping_mid360_sim.sh`、`mapping_hgvd_mid360_sim.sh` 共用）。无 `--stop`，停止用 `bash scripts/helper/kill_all.sh`。

**流程图**：

```mermaid
flowchart LR
    G["Gazebo simple_car + MID360"] --> L["/livox/lidar + /livox/imu"]
    L --> LIO["FAST-LIO / Point-LIO / Super-LIO"]
    LIO --> IF["lio_interface"] --> SS["sensor_scan_generation<br/>/odom + TF odom→base_footprint"]
    IF --> GS["GroundSeg<br/>efficient_online_segmentation"]
    SS --> GS
    GS --> GO["/ground_seg/odom + /no_ground_cloud"]
    GO --> SCAN["SCAN-Planner<br/>body_pose_topic=/ground_seg/odom<br/>cloud_topic=/no_ground_cloud"]
    SCAN --> CMD["/cmd_vel"] --> G
    SCAN --> RV["SP-RViz<br/>2D Goal Pose"]
    GS --> RV
```

---

### 3.3 `mapping_mid360_sim.sh` — MID360 driver + FAST-LIO + TARE + FAR + SCAN-Planner

**功能**：完整的 MID360 三维建图/自主探索链路。默认使用 **livox_ros_driver2 硬件驱动**（MID360 实机），也可传 `sim:=true` 切到 Gazebo 验证同一套规划栈。

```text
livox_ros_driver2 (MID360 PointCloud2 + IMU)
  -> FAST-LIO -> lio_interface -> sensor_scan_generation (/odom + TF)
  -> TARE Planner（前沿探索，输出 /way_point，脚本重映射为 /tare_waypoint）
  -> FAR Planner（world_frame:=odom，/goal_point:=/tare_waypoint，输出 /way_point）
  -> tare_scan_goal_bridge（/way_point -> /tare_scan/goal）
  -> SCAN-Planner（局部轨迹 + closed_loop_controller_car）-> /cmd_vel
```

**实机用法**（默认）：

```bash
bash scripts/3dslam/mapping_mid360_sim.sh
bash scripts/3dslam/mapping_mid360_sim.sh rviz:=false
bash scripts/3dslam/mapping_mid360_sim.sh --dry-run
bash scripts/3dslam/mapping_mid360_sim.sh --stop
```

**Gazebo 联调**（无 MID360 硬件时）：

```bash
bash scripts/3dslam/mapping_mid360_sim.sh sim:=true gazebo_gui:=false rviz:=false
```

**实现与参数要点**：

- 实机启动 `gld_robot_description_launch.py` 提供 `base_footprint→chassis→livox_frame` 静态 TF（实机外参需按 `gld_robot_description` README 标定）；同时启动 `livox_ros_driver2 fast_lio_msg_MID360_launch.py`（PointCloud2，和 FAST-LIO `mid360.yaml` 匹配）。
- 先等待 `/odom` 收到首条消息，再启动 TARE / FAR / GoalBridge / SCAN，避免 TARE 在 `/clock` 尚未就绪时以 `Start time is zero` 退出。
- TARE 只启动 `tare_planner_node`，不启动它自带的 goal bridge/waypoint follower；TARE 的 `/way_point` 重映射为 `/tare_waypoint` 给 FAR。FAR 使用 `far_planner` 节点名加载 `lio_sim.yaml`，并通过 `world_frame:=odom` 统一到 odom 系。
- `far_planner_lio.launch.py` 自带的 VFH 局部控制器不启动；**`/cmd_vel` 仅由 `closed_loop_controller_car` 发布**。
- 参数：`sim:=false|true`（默认 false）、`gazebo_gui:=true|false`（仅 sim）、`rviz:=true|false`（默认 true，显示 TARE RViz 配置）、`--dry-run`、`--stop`。环境变量：`TARE_CONFIG`、`FAR_CONFIG` 可覆盖默认 YAML；`STARTUP_TIMEOUT` 默认 90 秒。
- tmux 会话：`mid360_3d`。停止用 `--stop` 或 `bash scripts/helper/kill_all.sh`。

**流程图**（默认硬件 driver，`sim:=true` 时把最左侧 driver 换成 Gazebo 即可）：

```mermaid
flowchart LR
    D["livox_ros_driver2<br/>sim:=true 时换为 Gazebo"] --> FL["FAST-LIO"]
    RT["gld_robot_description<br/>base_footprint→livox_frame"] -.-> IF["lio_interface"]
    RT -.-> SS["sensor_scan_generation<br/>/odom + TF"]
    FL --> IF --> SS
    SS --> TARE["TARE Planner<br/>tare_planner_node"]
    SS --> TER["terrain_cloud_generator"]
    SS --> SCAN["SCAN-Planner<br/>scan_planner_car_lio_launch.py"]
    SS --> FAR["FAR Planner<br/>world_frame:=odom"]
    TER --> FAR
    TARE -->|/tare_waypoint| FAR
    FAR -->|/way_point| BR["tare_scan_goal_bridge"]
    BR -->|/tare_scan/goal| SCAN
    SCAN -->|/planning/bspline| CTRL["closed_loop_controller_car"]
    CTRL -->|/cmd_vel| BASE["机器人底盘<br/>sim:=true 时为 Gazebo"]
```

> FAR 的 VFH 局部控制器不启动；TARE 的探索目标是 FAR 的全局目标，SCAN 的轨迹规划目标来自 FAR 的 `/way_point`。

---

## 4. scripts/helper

### 4.1 `kill_all.sh`

**功能**：统一清理本项目的 ROS 2 / Gazebo / RViz 进程和 tmux 会话。最后阶段会递归扫描 `scripts/**/*.sh` 中的 `SESS=` / `SESSION=`，只关闭项目脚本创建的会话。

```bash
bash scripts/helper/kill_all.sh            # 默认，先按 ros2 检测
bash scripts/helper/kill_all.sh --dry-run  # 只列出，不实际操作
bash scripts/helper/kill_all.sh -f         # 强制跳过检测，按进程名杀
bash scripts/helper/kill_all.sh --help
```

> 这是全局清理，不只是关闭单个脚本；多数脚本的 `--stop` 会转到这里。

### 4.2 `mapping_carto_2dlidar_bag_play_and_save.sh`

**路径**：`scripts/helper/mapping_carto_2dlidar_bag_play_and_save.sh`

**功能**：Cartographer 2D bag 主脚本的内部 Bag 窗口助手：`ros2 bag play --clock --topics horizontal_laser_2d imu`；回放完成后调用 `/finish_trajectory`、`/write_state`，再用 `cartographer_pbstream_to_ros_map` 导出 `map.pgm/map.yaml`。一般不直接运行，由 `2dslam/mapping_carto_2dlidar_bag.sh` 调用。

参数顺序：`<bag_path> <rate> <delay> <start_offset|""> <save_map:true|false> <run_dir>`。

### 4.3 `mapping_rf2o_2dlidar_bag_play_and_save.sh`

**路径**：`scripts/helper/mapping_rf2o_2dlidar_bag_play_and_save.sh`

**功能**：RF2O bag 主脚本的内部 Bag 窗口助手：回放 `horizontal_laser_2d` + `/clock`，结束后 `map_saver_cli` 保存地图。一般不直接运行，由 `2dslam/mapping_rf2o_2dlidar_bag.sh` 调用。

参数顺序：`<bag_path> <rate> <delay> <start_offset|""> <save_map:true|false> <map_prefix> <run_dir>`。

### 4.4 `save_map.sh`

**功能**：用 `nav2_map_server map_saver_cli` 保存当前 `/map` 为 `map.pgm + map.yaml`，并软链接到 `install/nav2_planner_bringup/share/nav2_planner_bringup/map/` 供 launch 加载。需要有节点正在发布可保存的 `/map`。默认前缀 `src/bringup/nav2_planner_bringup/map/robo_map`。

```bash
bash scripts/helper/save_map.sh
bash scripts/helper/save_map.sh /abs/path/my_map
```

### 4.5 `save_pcd.sh`

**功能**：触发 FAST-LIO 的 `/map_save`（或 `/laserMapping/map_save`）服务，把 ikdtree 地图 `test.pcd` 移到 `src/bringup/nav2_planner_bringup/pcd/robo_map.pcd`，把稠密累积 `PCD/dense_map.pcd` 复制为 `dense_map.pcd`，并软链接到 `install/nav2_planner_bringup/share/nav2_planner_bringup/pcd/`。需要 FAST-LIO 节点正在运行，且 `pcd_save.pcd_save_en=true` 才可得到 dense 点云。

```bash
bash scripts/helper/save_pcd.sh
```

### 4.6 `show_tf_tree.sh`

**功能**：执行 `ros2 run tf2_tools view_frames`，生成当前 TF 关系图（`frames_*.gv/.pdf` 等，位于执行目录），用于排查坐标系/TF 断链。

```bash
bash scripts/helper/show_tf_tree.sh
```

### 4.7 `pgm_to_image.py`

**功能**：PGM 地图转 PNG/JPG。适合把 `/map` 保存的地图快速预览。

```bash
python3 scripts/helper/pgm_to_image.py src/bringup/nav2_planner_bringup/map/test_map__2.pgm
python3 scripts/helper/pgm_to_image.py map.pgm -o /tmp/map.jpg --format jpg
```

**选项**：`-o/--output`（默认同目录同名改后缀）、`--format png|jpg`（默认 png）。

### 4.8 `view_pcd.py`

**功能**：PCD 点云统计/可视化查看器，支持 Z 轴过滤与体素降采样。

```bash
python3 scripts/helper/view_pcd.py robo_map.pcd
python3 scripts/helper/view_pcd.py robo_map.pcd --zmin -0.2 --zmax 2.5 --voxel 0.05
python3 scripts/helper/view_pcd.py robo_map.pcd --no-view   # 只看统计
```

---

## 5. scripts/build

### 5.1 `build.sh`

**功能**：在工作空间根目录执行 `colcon build --executor sequential`，使用 Release、固定 `MAKEFLAGS=-j2`、`-DCMAKE_POLICY_VERSION_MINIMUM=3.5`；额外参数透传给 colcon。

```bash
bash scripts/build/build.sh
bash scripts/build/build.sh --packages-select cartographer_bag_tools
bash scripts/build/build.sh --cmake-clean-cache   # 目录迁移后首次构建可用
```

### 5.2 `build_dddmr_humble.bash`

**功能**：只编译 DDDMR 相关四个包（`dddmr_global_planner`、`dddmr_global_python`、`dddmr_local_planner`、`dddmr_explorer`），独立输出到 `build_dddmr/` 与 `install_dddmr/`，不改主 `build/install`。脚本会清理前缀环境后 source `/opt/ros/humble/setup.bash`；并行度由 `CMAKE_BUILD_PARALLEL_LEVEL`（默认4）和 `MAKEFLAGS`（默认 -j4）控制。

```bash
bash scripts/build/build_dddmr_humble.bash
```

---

## 6. scripts/roboairy

这些都是 RoboSense Airy **数据集 / rosbag** 流程，不是 Gazebo 仿真，因此不画仿真流程图。传感器标识为 `airy`（不是 2D 单线雷达，也不是 MID360）。

**重要现状**：

- 默认包路径：`/dataset/robosense/robosenseAiry-slamtoolbox` 或 `/dataset/robosense/mapping`。当前 WSL 里 `/dataset` 不一定已挂载；不存在时把实际 bag 目录作为第一个参数传入。
- 自动回放 bag 的脚本：`robo_mapping_carto_airy_bag.sh`、`exploration_tare_airy_bag.sh`（它们把 `$BAG_DIR/robosenseAiry-slamtoolbox_0.db3` 传给 `ros2 bag play ... --clock`）。
- **`robo_mapping_airy_bag.sh`、`robo_mapping_pointlio_airy_bag.sh`、`robo_mapping_superlio_airy_bag.sh`、`robo_nav2_airy_bag.sh`、`robo_scan_planner_airy_bag.sh` 当前的 bag 播放窗口在脚本中被注释掉了**。它们只启动算法节点；需要另开终端，在所有节点起来后手动播放：
  ```bash
  ros2 bag play /实际/bag目录 --clock
  ```
- `robo_mapping_airy_bag.sh` / pointlio / superlio 包含 `pc2laser` 等完整 3D→2D 链路；`robo_mapping_carto_airy_bag.sh` 的 Cartographer 仍走 `pointcloud_to_laserscan` 的 `/scan (LaserScan)`，不是新的 MID360 `/cloud_2d` PointCloud2 链路。

| 脚本 | 功能 | tmux 会话 | 用法 / 说明 |
|---|---|---|---|
| `robo_mapping_airy_bag.sh` | FAST-LIO + lio_interface + sensor_scan + pc2laser + slam_toolbox 建图；FAST-LIO 自带3D RViz | `robo_mapping` | `bash scripts/roboairy/robo_mapping_airy_bag.sh [bag路径]`；bag 需手动回放（见上）；保存地图用 `helper/save_map.sh`，保存点云用 `helper/save_pcd.sh` |
| `robo_mapping_carto_airy_bag.sh` | bag → FAST-LIO → lio_interface → sensor_scan → pc2laser(`/scan`) → Cartographer 2D；**自动开始播放 bag** | `robo_mapping_carto` | `bash scripts/roboairy/robo_mapping_carto_airy_bag.sh [bag目录]`；默认 `/dataset/robosense/robosenseAiry-slamtoolbox`；脚本末尾打印 `WriteState` + `FinishTrajectory` + `pbstream_to_ros_map` 保存命令 |
| `robo_mapping_pointlio_airy_bag.sh` | Point-LIO + lio_interface + sensor_scan + pc2laser + slam_toolbox | `robo_mapping_pointlio` | `bash scripts/roboairy/robo_mapping_pointlio_airy_bag.sh [bag路径]`；bag 需手动回放；保存用 `helper/save_map.sh`、`helper/save_pcd.sh` |
| `robo_mapping_superlio_airy_bag.sh` | Super-LIO + lio_interface + sensor_scan + pc2laser + slam_toolbox | `robo_mapping_superlio` | `bash scripts/roboairy/robo_mapping_superlio_airy_bag.sh [bag路径]`；bag 需手动回放 |
| `robo_nav2_airy_bag.sh` | FAST-LIO + KISS-Matcher 重定位 + Nav2 导航（先验 PGM/PCD） | `robo_nav2` | `bash scripts/roboairy/robo_nav2_airy_bag.sh [bag路径]`；先确认 `.pgm/.yaml` 与 `dense_map.pcd` 配置；bag 需手动回放；RViz 里先给 `2D Pose Estimate` 再 `Nav2 Goal` |
| `robo_scan_planner_airy_bag.sh` | bag → FAST-LIO → lio_interface → sensor_scan → SCAN-Planner（ESDF + 局部规划）；带 SP-RViz | `robo_scan_planner` | `bash scripts/roboairy/robo_scan_planner_airy_bag.sh [bag路径]`；bag 需手动回放；SP-RViz 里用 `2D Goal Pose` 发目标 |
| `exploration_tare_airy_bag.sh` | bag → FAST-LIO → lio_interface → sensor_scan → TARE 自主探索；含 RViz 窗口（本次已修正其 `new_win`/根路径调用） | `tare_bag` | `bash scripts/roboairy/exploration_tare_airy_bag.sh [bag目录]`；默认 `/dataset/robosense/robosenseAiry-slamtoolbox`；**自动播放 bag**。以 `--clock` 回放，bag 需要与 TARE 一起工作 |

**停止 Airy 脚本**：用 `bash scripts/helper/kill_all.sh`；或只关闭对应会话，例如 `tmux kill-session -t robo_mapping`。多数 Airy 脚本启动时会先清理同一会话。

---

## 附：快速索引

| 目录 | 脚本数 | 说明 |
|---|---:|---|
| `scripts/2dslam/` | 13 | 11 个仿真（含 5 个 mapping、4 个 nav2、2 个 exploration）+ 2 个 2D bag |
| `scripts/3dslam/` | 3 | 1 个 MID360 完整 driver/LIO/TARE/FAR/SCAN 链路 + 2 个 3D SCAN-Planner 仿真 |
| `scripts/helper/` | 8 | 通用清理、bag 助手、地图/PCD/TF/PGM 工具 |
| `scripts/build/` | 2 | 编译 |
| `scripts/roboairy/` | 7 | Airy 数据集建图/导航/探索 |

相关文档：

- `../docs/cartographer_mid360_cloud2d.md` — MID360 三维点云切层投影成 `/cloud_2d` 的 Cartographer 链路、验证与调参。
- `../docs/cartographer_carto_sim.md` — 2D 单线雷达 Cartographer 仿真。
- `../docs/cartographer_carto_bag.md` — 2D bag Cartographer。
- `../docs/cartographer_bag_mapping.md` — 2D bag RF2O + slam_toolbox。
- `../README.md` — 工作空间总体说明和依赖。
