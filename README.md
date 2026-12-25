# LIO_Nav

[English Documentation](./README_EN.md)

源码按驱动、仿真、定位、规划和系统集成等功能域组织，完整目录及迁移后构建方法见 [源码目录管理](src/README.md)。

基于 ROS 2 的 3D LiDAR 自主导航系统

[![ROS2](https://img.shields.io/badge/ROS2-Humble-22313F?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu)](https://releases.ubuntu.com/22.04/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

<p>
  <img src="docs/KISS%20show.gif" alt="KISS demo 1" width="48%" style="margin-right: 25px;">
  <img src="docs/KISS%20show_2.gif" alt="KISS demo 2" width="48%">
</p>

**LIO_Nav2_ROS2** 是一个面向四轮滑移转向机器人的 ROS 2 Humble 导航工作空间。系统以 Livox MID-360 / RoboSense Airy 3D LiDAR 和 IMU 为核心传感器，集成 LiDAR-Inertial Odometry (LIO) 里程计、2D SLAM 建图、3D 点云重定位和 Nav2 导航框架。支持 **Gazebo 仿真**、**实机部署**和**数据集回放**。具体效果见 [知乎](https://zhuanlan.zhihu.com/p/2079912666554962334)

核心特性：

- **多种 LIO 后端** — FAST-LIO2、Point-LIO、**Super-LIO** 可灵活切换
- **双 SLAM 后端** — SLAM Toolbox 与 **Cartographer** 可选，Cartographer 自带回环检测和纯定位
- **3D 重定位** — KISS-Matcher + small_gicp 全局重定位，或 Cartographer 纯定位
- **传感器兼容** — 同时支持 Livox MID-360 和 **RoboSense Airy**
- **仿真-实机一致性** — 同一套导航栈，仅传感器驱动和 URDF 不同
- **本机运行** — 所有启动、建图、导航脚本均为本机一键运行（tmux 多窗口组织）
- **完整工具链** — 构建、建图、保存地图、导航全流程脚本化
- **2D 单线 LiDAR 导航** — 标准差分小车（`diff_robot_2d`）+ 单线 LaserScan + Cartographer 2D SLAM + Nav2 在线导航
- **SCAN-Planner 局部避障** — B-spline 轨迹优化 + A* 绕障的局部反应式规划器（替代 Nav2 局部规划）
- **自主探索** — TARE / FAR Planner 大范围自主探索规划器，配合 LIO 在未知室内环境自动覆盖建图

本仓库的启动、建图、导航、保存地图等所有操作均已封装为 `scripts/` 目录下的一键脚本（使用 tmux 多窗口组织各节点，便于查看日志）。所有脚本均在**工程根目录**下运行。

---

## 1. 环境要求

- **操作系统**：Ubuntu 22.04
- **ROS 2**：Humble Hawksbill
- **Gazebo**：Fortress
- **Livox-SDK2**：实机模式需要，需自行编译
- **推荐**：本机编译运行

## 2. 构建

```bash
source /opt/ros/humble/setup.bash
cd scripts
./build/build.sh
```

`build/build.sh` 等价于：

```bash
MAKEFLAGS="-j12" colcon build --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

如果卡死了，可以采用更少的线程数编译，如下编译命令
```bash
MAKEFLAGS="-j4" colcon build --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

KISS-Matcher 和 small_gicp 随工作空间编译。KISS-Matcher 通过 CMake 查找本机预装的 MIT-SPARK ROBIN，依赖路径见 [环境搭建](环境搭建.md#42-重定位依赖)。构建完成后，启动节点前执行 `source install/setup.bash`。

## 3. 脚本总览

所有脚本位于 `scripts/` 目录，按功能分组如下：

| 类别 | 脚本 | 说明 |
|------|------|------|
| **工具** | `build/build.sh` | 编译整个工作空间 |
| | `helper/kill_all.sh` | 一键关闭所有节点 |
| | `docker_shutdown.sh` | 关闭 Docker 容器内节点（仅 Docker 模式） |
| | `helper/show_tf_tree.sh` | 生成 TF 树 |
| | `helper/save_map.sh` | 保存 2D 栅格地图 |
| | `helper/save_pcd.sh` | 保存 3D 点云地图 |
| | `helper/pgm_to_image.py` | PGM 地图转 PNG/JPG |
| | `helper/view_pcd.py` | PCD 点云查看器 |
| **仿真 · 建图（2dlidar）** | `2dslam/mapping_carto_2dlidar_sim.sh` | 2D 单线激光雷达 → Cartographer 2D 直接建图（`/scan_raw` LaserScan + `/imu` + `/odom_sim` 先验） |
| | `2dslam/mapping_rf2o_2dlidar_sim.sh` | 2D 单线激光雷达 → RF2O + slam_toolbox + Nav2/HGVD |
| **仿真 · 建图（mid360）** | `2dslam/mapping_mid360_sim.sh` | MID360 三维雷达 + LIO + SLAM Toolbox |
| | `2dslam/mapping_carto_mid360_sim.sh` | MID360 三维点云高度切片→2D PointCloud2 → Cartographer 2D；FAST-LIO `/odom` 先验（`use_odometry=true`） |
| **仿真 · 导航** | `2dslam/nav2_mid360_sim.sh` | Gazebo + FAST-LIO + KISS-Matcher + Nav2 |
| | `2dslam/nav2_carto_mid360_sim.sh` | Gazebo + FAST-LIO + Cartographer 纯定位 + Nav2 |
| **仿真 · 2D** | `2dslam/nav2_carto_2dlidar_sim.sh` | 2D 单线 LiDAR + Cartographer + Nav2 |
| | `2dslam/nav2_rf2o_2dlidar_sim.sh` | 2D 单线 LiDAR → RF2O → AMCL 重定位 → Nav2（需已有地图） |
| **仿真 · SCAN-Planner** | `3dslam/nav2_scan_mid360_sim.sh` | Gazebo + FAST-LIO + SCAN-Planner 局部避障 |
| | `3dslam/nav2_scan_seg_mid360_sim.sh` | Gazebo + LIO + GroundSeg + SCAN-Planner |
| | `map_then_scan.sh` | 先建图保存 PCD → SCAN-Planner 加载 PCD 全局规划 |
| **3D SLAM · 探索** | `3dslam/mapping_mid360_sim.sh` | MID360 driver → FAST-LIO → TARE → FAR → SCAN-Planner；默认实机驱动，`sim:=true` 切 Gazebo |
| | `2dslam/exploration_far_mid360_sim.sh` | Gazebo + FAST-LIO + FAR Planner 自主探索 |
| | `2dslam/exploration_hgvd_2dlidar_sim.sh` | 2D 单线 LiDAR + RF2O/SRF + slam_toolbox + HGVD |
| | `2dslam/mapping_hgvd_mid360_sim.sh` | MID360 + LIO + SLAM Toolbox + HGVD |
| **RoboSense Airy 数据集** | `roboairy/robo_mapping_airy_bag.sh` | FAST-LIO + SLAM Toolbox 建图 |
| | `roboairy/robo_mapping_carto_airy_bag.sh` | FAST-LIO + Cartographer 建图 |
| | `roboairy/robo_mapping_superlio_airy_bag.sh` | Super-LIO + SLAM Toolbox 建图 |
| | `roboairy/robo_mapping_pointlio_airy_bag.sh` | Point-LIO + SLAM Toolbox 建图 |
| | `roboairy/robo_nav2_airy_bag.sh` | FAST-LIO + KISS-Matcher + Nav2 导航 |
| | `roboairy/robo_scan_planner_airy_bag.sh` | SCAN-Planner + LIO 一体化 |
| | `roboairy/exploration_tare_airy_bag.sh` | rosbag + FAST-LIO + TARE |

> 仿真类脚本使用 tmux 多窗口替代 gnome-terminal，在工程根目录下直接运行即可（见各脚本头部注释）。

## 4. 工具脚本

### 4.1 编译 `build/build.sh`

见[第 2 节](#2-构建)。

### 4.2 关闭节点 `helper/kill_all.sh`

统一关闭仿真 / 实机 / 建图 / 导航的所有节点，自动识别 ROS 2 节点并按进程名清理，同时清理本项目创建的 tmux 会话（不影响其他会话）。

```bash
./scripts/helper/kill_all.sh              # 自动检测并清理
./scripts/helper/kill_all.sh --dry-run    # 只列出，不实际执行
./scripts/helper/kill_all.sh -f           # 强制模式：跳过 ros2 检测，直接按进程名杀
```

### 4.3 关闭容器 `docker_shutdown.sh`（仅 Docker 模式）

关闭 Docker 容器内所有 ROS 节点 / tmux 会话，并可选停止或删除项目容器。本机运行无需使用。

```bash
./scripts/docker_shutdown.sh            # 只清理容器内节点，容器保持运行
./scripts/docker_shutdown.sh --stop     # 清理节点后停止容器
./scripts/docker_shutdown.sh --rm       # 清理节点后删除容器
./scripts/docker_shutdown.sh --dry-run  # 只列出，不实际执行
```

### 4.4 TF 树 `helper/show_tf_tree.sh`

生成 TF 树 PDF（`tf2_tools view_frames`），用于排查 TF 断开 / 代价地图空白等问题。

```bash
cd scripts && ./helper/show_tf_tree.sh
```

### 4.5 保存 2D 地图 `helper/save_map.sh`

用 `map_saver_cli` 保存 2D 栅格地图（`.pgm` + `.yaml`），并软链到 `install/` 供 launch 引用。

```bash
./scripts/helper/save_map.sh [输出路径]   # 默认 src/bringup/nav2_planner_bringup/map/robo_map
```

### 4.6 保存 3D 点云 `helper/save_pcd.sh`

触发 FAST-LIO 的 `/map_save` 服务，保存 ikdtree 地图（`robo_map.pcd`）与稠密累积点云（`dense_map.pcd`，KISS-Matcher 重定位用），并软链到 `install/`。

```bash
./scripts/helper/save_pcd.sh
```

> 需 FAST-LIO 正在运行；稠密点云需在 FAST-LIO 配置中开启 `pcd_save.pcd_save_en: true`。

### 4.7 PGM 转图 `helper/pgm_to_image.py`

将 ROS 地图 PGM 转成 PNG/JPG 便于查看。

```bash
python3 scripts/helper/pgm_to_image.py <pgm文件> [-o 输出路径] [--format png|jpg]
```

### 4.8 PCD 查看器 `helper/view_pcd.py`

PCD 点云查看器，支持 Z 轴过滤、体素降采样、尺寸统计。

```bash
python3 scripts/helper/view_pcd.py <pcd文件> [--zmin 下界] [--zmax 上界] [--voxel 体素] [--no-view]
```

## 5. 仿真 · 建图

> **脚本目录与命名约定**
> `scripts/` 按用途分为以下目录，入口命令都带目录，例如 `bash scripts/2dslam/mapping_carto_mid360_sim.sh`：
> - `scripts/2dslam/`：2D 建图、导航、探索工作流（包括 MID360 三维点云切层投影后做二维建图/导航的版本）。
> - `scripts/3dslam/`：SCAN-Planner、GroundSeg 等三维导航/探索流程。
> - `scripts/roboairy/`：RoboSense Airy 数据集/rosbag 流程。
> - `scripts/helper/`：`kill_all.sh`、bag 回放保存助手、存图、TF 查看、PGM/PCD 查看工具。
> - `scripts/build/`：编译脚本。
>
> 工作流脚本文件名为 `<功能>_<方法>_<传感器>_<模式>.sh`；辅助/通用工具保留简短原名。
> - `2dlidar`：二维单线激光雷达，直接使用 `LaserScan` / `MultiEchoLaserScan` 做二维建图/导航，**不经过三维点云切层投影**。例：`2dslam/mapping_carto_2dlidar_sim.sh`、`2dslam/nav2_carto_2dlidar_sim.sh`、`2dslam/mapping_rf2o_2dlidar_bag.sh`。
> - `mid360`：MID360 三维激光雷达。Cartographer 版本先用 `pointcloud_to_cloud2d` 保留 0.3–2.0 m 高度切片并把 `z` 置 0，发布 `/cloud_2d (PointCloud2)`，Cartographer 以 `num_point_clouds=1, points2:=/cloud_2d` 消费。例：`2dslam/mapping_carto_mid360_sim.sh`、`2dslam/nav2_carto_mid360_sim.sh`、`3dslam/mapping_mid360_sim.sh`。
> - `airy`：RoboSense Airy 三维激光雷达数据集/rosbag 回放。例：`roboairy/robo_mapping_carto_airy_bag.sh`、`roboairy/exploration_tare_airy_bag.sh`。
> - 模式：`sim` = Gazebo 仿真，`bag` = rosbag 回放。
> - `2dslam/mapping_carto_mid360_sim.sh` 的 `cartographer_mid360_full.lua` 设置 `use_odometry=true`，从 FAST-LIO→lio_interface→sensor_scan_generation 得到 `/odom` 作为位姿先验。
>
> **Cartographer 配置位置**：本工作空间的 7 个 Cartographer Lua 配置统一放在 `src/tools/cartographer_bag_tools/config/`；`nav2_planner_bringup/launch/cartographer_*_launch.py` 虽然保留原文件名，但已改为从 `cartographer_bag_tools` 的安装 `config/` 目录加载。上游官方 `backpack_2d.lua` 仍由 `cartographer_ros` 系统包提供。
>
> 每个脚本的功能、参数、停止方式，以及 14 个仿真脚本对应的 Mermaid 流程图，见 [`scripts/README.md`](scripts/README.md)。

### 5.1 `2dslam/mapping_mid360_sim.sh` — Gazebo + LIO + SLAM Toolbox

默认建图流程，可选 LIO 算法（第一个参数）：

```bash
./scripts/2dslam/mapping_mid360_sim.sh [0|1|2]
# 0 = fast-lio（默认）  1 = point-lio  2 = super-lio
```

启动窗口：`GUI控制 | Gazebo | LIO | lio_interface | sensor_scan | pc2laser | RViz | slam_toolbox`。

查看输出：

```bash
tmux attach -t mapping_sim   # Ctrl-b n/p 切窗口, Ctrl-b d 退出
```

### 5.2 `2dslam/mapping_carto_mid360_sim.sh` — MID360 三维点云切层投影二维 + FAST-LIO 位姿先验 Cartographer

Cartographer 不直接消费 3D 点云或 LaserScan，而是消费压缩到 2D 的 `PointCloud2`：Gazebo `/livox/lidar` → 高度 0.3–2.0 m 切片、`z=0` → `/cloud_2d` → Cartographer（`points2`）。FAST-LIO 的位姿经 `lio_interface → sensor_scan_generation` 生成 `/odom`，以 `use_odometry=true` 作为位姿先验。

```bash
./scripts/2dslam/mapping_carto_mid360_sim.sh
```

建图完成后保存地图（脚本尾部有提示）：

```bash
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
    -pbstream_filename .../map.pbstream -map_filestem .../my_map
```

### 5.3 `2dslam/mapping_carto_2dlidar_sim.sh` — 2D 单线激光雷达直接二维建图

`2dlidar` 版本直接消费 Gazebo 的 `/scan_raw (LaserScan)` + `/imu`，并以 `/odom_sim` 作为轮式里程计先验；不经过 `pointcloud_to_cloud2d`，也不是 MID360 三维点云切层。

```bash
./scripts/2dslam/mapping_carto_2dlidar_sim.sh
```

对应 bag 入口：`2dslam/mapping_carto_2dlidar_bag.sh`（直接使用 `MultiEchoLaserScan`）。RF2O 版本：`2dslam/mapping_rf2o_2dlidar_sim.sh` / `2dslam/mapping_rf2o_2dlidar_bag.sh`。

## 6. 仿真 · 导航

### 6.1 `2dslam/nav2_mid360_sim.sh` — KISS-Matcher + Nav2

基于先验 PCD 地图的 3D 重定位导航。

```bash
./scripts/2dslam/nav2_mid360_sim.sh
```

> 前置：已建好 `.pgm`/`.yaml` 地图（`my_nav2_launch.py` 中 `map_yaml_file` 指向它）和 `.pcd` 点云（`src/localization/relocalization/config/relocalization.yaml` 中 `prior_pcd_file` 指向它）。在 RViz 中用 "2D Pose Estimate" 给初始位姿，再用 "Nav2 Goal" 发目标。

### 6.2 `2dslam/nav2_carto_mid360_sim.sh` — Cartographer 纯定位 + Nav2

用 Cartographer 纯定位替代 KISS-Matcher，加载 `.pbstream` 地图发布 `map→odom`，配合 map_server 加载 `.pgm` 静态地图。

```bash
./scripts/2dslam/nav2_carto_mid360_sim.sh
```

> 前置：`map.pbstream` 已准备好，且 Nav2 `map_server` 加载的 `.pgm` 与 pbstream 对应。

## 7. 仿真 · 2D 单线 LiDAR

### `2dslam/nav2_carto_2dlidar_sim.sh`

标准差分小车（`diff_robot_2d`）+ 单线 LaserScan + Cartographer 2D SLAM + Nav2 在线导航，无需预建图。

```bash
./scripts/2dslam/nav2_carto_2dlidar_sim.sh [world]
# world 默认 indoor_2d（src/simulation/get_urdf/worlds/indoor_2d.world）
```

在 RViz 中用 "2D Goal Pose" 发目标，机器人实时建图并自主导航。

## 8. 仿真 · SCAN-Planner

SCAN-Planner 是 B-spline 轨迹优化 + A* 绕障的局部反应式规划器，用于需要比 Nav2 更激进的局部避障场景。

### 8.1 `3dslam/nav2_scan_mid360_sim.sh` — LIO + SCAN-Planner 联合仿真

```bash
./scripts/3dslam/nav2_scan_mid360_sim.sh
# 0=FAST-LIO（默认），1=Point-LIO，2=Super-LIO
./scripts/3dslam/nav2_scan_mid360_sim.sh 1
# 只检查依赖并预览命令，不启动或停止进程
./scripts/3dslam/nav2_scan_mid360_sim.sh 0 --dry-run
```

启动窗口：`Gazebo | CloudConvert | LIO | lio_interface | sensor_scan | SCAN | SP-RViz`。脚本与 `2dslam/mapping_mid360_sim.sh` 一样使用 `new_win "窗口名" "命令"`，在 `case` 的 0/1/2 分支中分别设置 `LIO_WIN`、`LIO_CMD` 和 `LIO_IFACE`。切到 SP-RViz 窗口用 "2D Goal Pose" 点目标开始规划。
脚本适配 `simple_car` 的 50 线仿真雷达：转换 `/livox/lidar` 为带 ring/time 字段的 `/velodyne_points`，
使用仿真时间，并按 URDF 中同位安装的雷达/IMU 覆盖外参。
等待 `/clock` 和 `/odom` 首条消息后才启动后续阶段；超时可用 `tmux attach -t scan_gz` 查看日志。
FAST-LIO、Point-LIO 在此导航脚本中关闭全程 PCD 累积保存。脚本只替换自身 `scan_gz` 会话，不再全局强制结束同名进程。

需要 GroundSeg 去除地面时运行：

```bash
./scripts/3dslam/nav2_scan_seg_mid360_sim.sh 0
```

该脚本启动 `Gazebo | FAST-LIO | lio_interface | sensor_scan | GroundSeg | SCAN | SP-RViz`。
FAST-LIO 使用原始 `/livox/lidar`；GroundSeg 同步 `/registered_scan` 与 `/odom`，
在局部坐标中分类，再筛选原始配准点，输出保留 `odom` 坐标和时间戳。SCAN-Planner 的输入为：

分割脚本的 FAST-LIO 分支设置 `point_filter_num:=1 dense_publish_en:=true`，
避免预处理抽点使地面分割缺少样本；匹配用的 `filter_size_surf` 仍按 YAML 配置。
这里的稠密点云仍会经过盲区、无效点过滤等处理，不等同于原始雷达全部点。

| 输入 | 话题 | 坐标系与用途 |
| --- | --- | --- |
| 车体位姿 | `/ground_seg/odom` | GroundSeg 原样转发对应帧的 `/odom`（`odom -> base_footprint`），供规划与控制使用 |
| 地图更新位姿 | `/ground_seg/odom` | 与非地面点云配对的车体位姿，供局部地图与射线更新使用 |
| 非地面点云 | `/no_ground_cloud` | GroundSeg 从 `/registered_scan` 筛选出的 `odom` 系点云 |

脚本设置 `cloud_is_world:=true`，规划器直接使用配准坐标，不再用最新位姿变换非地面点云。
分割使用时间戳严格相同的配准点云和位姿，匹配不到则不输出该帧。
GroundSeg 不查询或广播 TF；分类时用 YAML 的车体到雷达外参（需与模型一致）。
包内另保留 `cloud_only_segmentation.launch.py` 单点云入口，使用方法见
[GroundSeg 功能包说明](src/perception/GroundSeg/efficient_online_segmentation/README.md)。
位姿输出保留输入的 pose、twist、协方差和坐标系，与两份点云时间戳相同。
其他节点继续维护机器人 TF；规划器与控制器均使用仿真时间。
在 SP-RViz 中使用 "2D Goal Pose" 指定目标后，闭环控制器输出 `/cmd_vel`。

该去地面导航入口使用新增的差速小车控制器 `closed_loop_controller_car`，
配置、接口和验证方法见 [差速控制器说明](docs/scan_car_controller.md)。
两种控制方式的公式与示意图见 [Car 与 Legacy 控制器对比](docs/scan_controller_comparison.md)。

### 8.2 `map_then_scan.sh` — 建图后加载 PCD 全局规划

两步流程：先用 GUI 遥控建图并保存 PCD，再用 SCAN-Planner 加载完整 PCD 地图做全局规划（`use_pcd_map:=true`）。

```bash
./scripts/map_then_scan.sh
```

保存 PCD：

```bash
source install/setup.bash && ros2 service call /map_save std_srvs/srv/Trigger
# 然后把 PCD 拷到 src/bringup/nav2_planner_bringup/pcd/test_world.pcd，重新运行本脚本
```

## 9. 仿真 · 自主探索

### 9.1 `3dslam/mapping_mid360_sim.sh` — MID360 driver + FAST-LIO + TARE + FAR + SCAN-Planner

完整的 MID360 三维建图/自主探索流程。默认使用 `livox_ros_driver2` 实机驱动，先等 `/odom` 就绪，再启动 TARE（探索目标）→ FAR（全局可见图规划）→ goal bridge → SCAN-Planner（局部轨迹与 `/cmd_vel`）。TARE 输出重映射为 `/tare_waypoint` 给 FAR；FAR 的 `/way_point` 经桥接转成 `/tare_scan/goal`。FAR 自带 VFH 控制器不启动，`/cmd_vel` 只由 `closed_loop_controller_car` 发布。

```bash
# 实机 MID360（默认）
./scripts/3dslam/mapping_mid360_sim.sh

# 无硬件时用 Gazebo 验证同一套规划链路
./scripts/3dslam/mapping_mid360_sim.sh sim:=true gazebo_gui:=false rviz:=false
./scripts/3dslam/mapping_mid360_sim.sh --dry-run
./scripts/3dslam/mapping_mid360_sim.sh --stop
```

实机前置：MID360 的网络配置、`gld_robot_description` 中的安装外参；详细参数点和流程图见 [`scripts/README.md`](scripts/README.md#33-mapping_mid360_simsh--mid360-driver--fast-lio--tare--far--scan-planner)。

### 9.2 `2dslam/exploration_far_mid360_sim.sh` — FAR Planner 自主探索

FAR Planner 可见图（visibility graph）全局规划器。

```bash
./scripts/2dslam/exploration_far_mid360_sim.sh
```

> 依赖 `GAZEBO_MODEL_PATH` 指向数据集目录里的模型（脚本已自动设置）。操作：RViz 里点 "Goalpoint" 按钮，再点地图设目标点。

## 10. RoboSense Airy 数据集（实机 / 回放）

以下脚本针对 RoboSense Airy 实机 / rosbag 数据集回放，通过脚本第一个参数指定本机数据集路径（原 Docker 挂载的 `/dataset` 对应本机 `/home/ros/dataset`）。数据集下载地址

* Google Drive : https://drive.google.com/drive/folders/1l8Ts39PHLIR1IYDnXauxOk8rdCijk1wr?usp=drive_link

下载后，将其解压即可

### 10.1 建图

| 脚本 | LIO 后端 | SLAM 后端 |
|------|----------|-----------|
| `roboairy/robo_mapping_airy_bag.sh [bag]` | FAST-LIO | SLAM Toolbox |
| `roboairy/robo_mapping_carto_airy_bag.sh` | FAST-LIO | Cartographer |
| `roboairy/robo_mapping_superlio_airy_bag.sh [bag]` | Super-LIO | SLAM Toolbox |
| `roboairy/robo_mapping_pointlio_airy_bag.sh [bag]` | Point-LIO | SLAM Toolbox |

示例：

```bash
./scripts/roboairy/robo_mapping_airy_bag.sh /home/ros/dataset/robosense/mapping
tmux attach -t robo_mapping   # 查看输出
```

建图完成后保存地图（见脚本尾部提示）：

```bash
./scripts/helper/save_map.sh   # 2D 栅格地图
./scripts/helper/save_pcd.sh   # 3D 点云地图
```

Cartographer 版保存方式不同（`WriteState` + `FinishTrajectory` + `pbstream_to_ros_map`），见 `roboairy/robo_mapping_carto_airy_bag.sh` 脚本尾部。

### 10.2 导航

`roboairy/robo_nav2_airy_bag.sh [bag]` — FAST-LIO + KISS-Matcher + Nav2。

```bash
./scripts/roboairy/robo_nav2_airy_bag.sh /home/ros/dataset/robosense/nav1
```

> 前置：已建好 `.pgm`/`.yaml` 地图（`my_nav2_launch.py`）和 `dense_map.pcd`（KISS-Matcher launch）。导航时先在 RViz 给 "2D Pose Estimate"，再给 "Nav2 Goal"。

### 10.3 SCAN-Planner 一体化

`roboairy/robo_scan_planner_airy_bag.sh` — bag → FAST-LIO → lio_interface → SCAN-Planner（ESDF 建图 + 局部规划）。

```bash
./scripts/roboairy/robo_scan_planner_airy_bag.sh
```

切到 SP-RViz 窗口（Fixed Frame: odom）用 "2D Goal Pose" 点目标。

### 10.4 TARE 回放

`roboairy/exploration_tare_airy_bag.sh` — rosbag + FAST-LIO + TARE 自主探索（无 GUI 遥控）。

```bash
./scripts/roboairy/exploration_tare_airy_bag.sh
```

## 11. 常见工作流

**仿真从建图到导航：**

```bash
# 1. 建图（任选其一）
./scripts/2dslam/mapping_mid360_sim.sh            # SLAM Toolbox
./scripts/2dslam/mapping_carto_mid360_sim.sh      # Cartographer（带回环）

# 2. 保存地图
./scripts/helper/save_map.sh
./scripts/helper/save_pcd.sh

# 3. 导航（任选其一）
./scripts/2dslam/nav2_mid360_sim.sh               # KISS-Matcher + Nav2
./scripts/2dslam/nav2_carto_mid360_sim.sh         # Cartographer 纯定位 + Nav2
```

**SCAN-Planner 局部避障：**

```bash
./scripts/3dslam/nav2_scan_mid360_sim.sh       # 在线
./scripts/map_then_scan.sh       # 先建图后加载 PCD
```

**清理：**

```bash
./scripts/helper/kill_all.sh                 # 关闭所有节点
```

## 12. 常见问题

**Gazebo 无法启动** — 残留进程阻止新实例启动，手动终止：

```bash
killall -9 gzserver gzclient
# 或 ./scripts/helper/kill_all.sh -f
```

**LIO 里程计发散** — 检查 IMU 和 LiDAR 话题是否有数据（`ros2 topic echo`），确认 `lidar_type` 与传感器匹配，检查 `use_sim_time` 设置。

**TF 断开 / 代价地图空白** — 进入 `scripts/` 后使用 `./helper/show_tf_tree.sh` 检查 TF 树，确认 `/scan` 正在发布，检查 `pointcloud_to_laserscan` 的目标坐标系是否与 LiDAR 坐标系一致。

**重定位失败** — 确认 PCD 文件存在且非空，在 RViz 中使用 "2D Pose Estimate" 给出大致初始位姿，或尝试 KISS-Matcher 全局重定位方案。

**KISS-Matcher 全局重定位一直失败** — 检查 `/registered_scan` 是否有数据，确认 `prior_pcd_file` 指向当前环境的 PCD；确保 `base_footprint` &rarr; `livox_frame` TF 可查询；让机器人原地旋转或移动一小段距离以增加累计点云重叠。

**TF 抖动或 Nav2 位姿跳变** — 检查是否启动了多个 `relocalization` 实例。同一时间只能有一个节点发布 `map` &rarr; `odom`。

**实机 LiDAR 无数据** — 检查网线连接，确认 `MID360_config.json` 中的 IP 地址，确认 Livox-SDK2 已安装。

**构建失败** — 清理后重新构建：

```bash
rm -rf build/ install/ log/
cd scripts
./build/build.sh
```

## 13. 致谢

本项目基于以下开源项目构建：

- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) — 紧耦合 LiDAR-IMU 里程计
- [Point-LIO](https://github.com/hku-mars/Point-LIO) — 高带宽 LiDAR-IMU 里程计
- [Super-LIO](https://github.com/hku-mars/Super-LIO) — 紧凑地图 LiDAR-IMU 里程计
- [Cartographer](https://github.com/cartographer-project/cartographer) — 2D/3D 图优化 SLAM
- [Nav2](https://github.com/ros-planning/navigation2) — ROS 2 导航框架
- [small_gicp](https://github.com/koide3/small_gicp) — 高效并行化 GICP 配准
- [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) — 快速全局点云配准 (ICRA 2025)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) — 2D 位姿图 SLAM
- [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2) — Livox LiDAR SDK
- [Sophus](https://github.com/strasdat/Sophus) — 李群 C++ 库
- [SCAN-Planner](https://github.com/HKUST-Aerial-Robotics/SCAN-Planner) — 局部反应式避障规划器（B-spline + A*）
- [TARE Planner](https://github.com/caochao39/tare_planner) — 大范围自主探索规划器
- [FAR Planner](https://github.com/HKUST-Aerial-Robotics/FAR_Planner) — 可见图全局规划器

## 14. 许可证
本项目依据 [MIT License](./LICENSE) 开源。
