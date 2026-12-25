# TARE + SCAN 目标点模式

> 更新说明：原先的 `scripts/2dslam/exploration_tare_mid360_sim.sh` 一键入口已删除；当前一键流程为 `scripts/3dslam/mapping_mid360_sim.sh`（driver/Gazebo → FAST-LIO → TARE → FAR → SCAN-Planner，默认实机 driver，`sim:=true` 可仿真）。本文下面的 TARE/SCAN 分立 launch 与手动启动方式仍然有效；新的完整脚本在 TARE 与 SCAN 之间加入了 FAR 全局规划，不要同时启动旧的 TARE waypoint_follower 或重复控制器。

链路：`/way_point` (PointStamped) → `tare_scan_goal_bridge` → `/tare_scan/goal`
(PoseStamped) → SCAN (`fsm.navi_mode=1`) → `/planning/bspline` →
`closed_loop_controller_car` → `/cmd_vel`。

## 编译与运行

在工作空间根目录，已有 SCAN 依赖包安装时：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select scan_planner tare_planner
source install/setup.bash
./scripts/2dslam/exploration_tare_mid360_sim.sh
```

首次编译、尚未构建 SCAN 依赖时，将 `--packages-select` 换成 `--packages-up-to`。
当前机器若遇到 Snap CMake 权限错误，可在 colcon 命令前加
`PATH=/snap/cmake/current/bin:$PATH`。

脚本默认 `LOCAL_PLANNER=scan`。保留旧控制器的运行方式：

```bash
LOCAL_PLANNER=waypoint ./scripts/2dslam/exploration_tare_mid360_sim.sh
```

无 Gazebo GUI：

```bash
GAZEBO_GUI=false ./scripts/2dslam/exploration_tare_mid360_sim.sh
```

Gazebo、FAST-LIO、lio_interface 和 sensor_scan_generation 已运行时，分别启动（两个终端）：

```bash
ros2 launch scan_planner scan_planner_car_lio_launch.py
```

```bash
ros2 launch tare_planner tare_scan_lio_launch.py
```

启动职责分离：

- `scan_planner_car_lio_launch.py`：SCAN 规划器和差速控制器，只读取 scan_planner 包配置；
  可用 `goal_topic`、`body_pose_topic`、`sensor_pose_topic`、`cloud_topic` 参数替换输入。
- `tare_scan_lio_launch.py`：TARE 探索、目标点桥接及 `world -> odom` 单位变换，
  不启动 SCAN 或小车控制器。
- sh 在 `Scan-Planner` 和 `TARE` 两个 tmux 窗口分别启动；旧 waypoint 模式不启动 SCAN。

不要同时运行旧 TARE launch、waypoint_follower 或另一个 SCAN 控制器。

## 坐标与参数

- `/odom`、`/registered_scan` 应都在 `odom` 帧，点云应是配准后的世界坐标点云。
- 桥接节点将其他帧的目标通过 TF 转到 `odom`；不会只改 frame_id。
- 桥接节点需要新鲜里程计及目标订阅者，再发送目标。
- 默认最短目标更新间隔 1 秒、平面位置变化阈值 0.3 米；期间缓存最新目标。
  参数为 `min_goal_interval`、`goal_change_distance`，里程计有效期参数为
  `odom_timeout`（默认 1 秒）。同一目标不周期重发，SCAN 自身负责执行期重规划。
- SCAN 现有手动模式固定目标高度为 0.25 m，里程计规划高度为输入 Z + 0.25 m。
  桥接保留转换后的 XY，并将输出目标 Z 覆盖为 `goal_height`（默认 0.25 m），
  不修改 TARE 原始探索点。launch 可传 `goal_height:=0.25`。注意 SCAN 当前手动模式仍固定
  使用自己的 0.25 m 高度，改变桥接参数不会自动改变 SCAN 的规划平面；两侧应保持一致。
  此配置适用于这次平地 simple_car 仿真；坡地使用前需统一高度定义。
- SCAN 包内的 `config/car_lio.yaml` 覆盖 SCAN 基础配置：规划器和控制器速度上限均为
  0.3 m/s，启用小车实测轨迹进度反馈，使用半径 0.3 m、偏移 0.13 m 的双圆柱膨胀。
- TARE 的 `/local_path` 仍然是探索路径显示，并不是小车最终执行的 SCAN 轨迹。
  RViz 添加 Marker `/optimal_list` 可观察 SCAN 优化轨迹；`/goal_point` 显示其目标。

## 检查

```bash
ros2 topic info /cmd_vel --verbose
ros2 topic echo /tare_scan/goal --once
ros2 topic echo /planning/bspline --once
ros2 param get /scan_planner_node fsm.navi_mode
ros2 param get /scan_planner_node fsm.use_controller_progress
```

`/cmd_vel` 应仅由 `closed_loop_controller_car` 发布。SCAN 未完成规划时不应期待车辆立即运动。
本次仅对接 `/way_point`，不接收 TARE 的完整参考路径；全局目标不可达时仍可能局部规划失败。

## 已完成验证（2026-12-20）

- `scan_planner`、`tare_planner` 编译成功。
- 桥接 ROS 测试覆盖启动等待、TF 转换、重复目标过滤、更新限频、过期里程计和非法坐标。
- Gazebo 无 GUI 联调：20 秒墙钟观测内里程计位移约 3.14 m，最大线速度约
  0.2998 m/s，且 `/cmd_vel` 仅有差速控制器一个发布者；持续收到 SCAN B 样条轨迹。
- 日志中出现碰撞段检测、避障优化及重规划成功；也有部分 A* 和优化失败后重试。
  本次验证说明输入、规划、控制闭环已接通，不代表完成全地图探索或验证了所有障碍场景。
- 测试结束已停止本次启动的仿真节点，用户可重新运行脚本查看。
