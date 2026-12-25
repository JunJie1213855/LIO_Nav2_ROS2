> 后续门口复现修正、当前 RPP 控制器和恢复参数见 [门口脱困调试](rf2o_door_recovery.md)。本文保留此前 DWB/柱子测试记录，运行配置以新文档和 YAML 为准。

# RF2O + Nav2 抖动与停滞调试

## 抓取结果

修改前从 `/evaluation` 收到 108 帧评分，保存其中前 12 帧完整候选轨迹。
原配置 `BaseObstacle.scale=10.0`：某前进候选的该项分数为
`124 × 10 = 1240`；原地旋转、微小倒车的总分约 55，导致控制器持续选择
不推进的动作。高软代价与轮廓碰撞拒绝是不同机制，修改保留后者。

原始记录与复测结果位于工作空间 `log/nav2_rf2o_debug/`，该目录为运行产物。

## 最终数据流

```text
controller_server ─┐
                  ├─ /cmd_vel_nav → velocity_smoother → /cmd_vel → Gazebo
behavior_server ──┘
```

`nav2_online_launch.py` 同时重映射控制器和恢复行为的输出，由生命周期管理器
激活平滑器。RF2O 配置采用 OPEN_LOOP、线加速度 0.2 m/s²、角加速度
0.5 rad/s²，并设置小速度死区与输入超时停止。避障和轮廓碰撞检查保留。

DWB 将 BaseObstacle 软代价权重调整为 0.02，加入 PreferForward，普通倒车
限速 0.05 m/s。Rotation Shim 与 ObstacleFootprint 继续工作。

HGVD 在地图扩容/原点变化时按目标世界坐标重新计算栅格索引，保留当前
NavigateToPose；已接受的目标不因前沿被观察而立即取消，但仍检查可达性。
`goal_min_duration_s=15.0` 限制评分驱动的频繁换点，不延迟无效目标或超时处理。

## 验证

- 第一轮 office_cpr 无 GUI、无 RViz 的完整 HGVD 仿真，110 秒采样行驶约
  8.65 m，净位移 5.25 m，并通过之前摆动的门口。
- 最终版本 office_cpr 完整探索链路采样 150 秒，行驶约 15.23 m，净位移
  8.18 m；累计收到 1999 帧 DWB 评分。输出 `/cmd_vel` 的发布者只有
  velocity_smoother，原始/平滑角速度最大相邻跳变分别为 0.60 / 0.0533 rad/s。
- 采样中原始线/角速度最大相邻跳变为 0.15 / 0.40，平滑输出为
  0.0233 / 0.0633。此值受采样间隔影响，不作为逐帧加速度上限的证明。
- HGVD ROS action 回归测试验证地图扩容保持目标、新占用目标仍会取消；
  同时运行原有 6 项规划器测试。
- 这属于有限场景回归，不能代替不同世界和窄通道的持续验证。

## 运行

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
colcon build --packages-select nav2_planner_bringup hgvd_exploration
source install/setup.bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
```

停止使用 `bash scripts/helper/kill_all.sh`。重新采集时，在已 source 的另一个终端：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 bag record /evaluation /cmd_vel_nav /cmd_vel /odom /odom_sim \
  /plan /local_plan /scan /tf /tf_static
```

`/evaluation` 包含大量候选轨迹；建议只在问题附近短时间采集，避免额外负载。

后续柱边到达与恢复改动见 [rf2o_pillar_recovery.md](rf2o_pillar_recovery.md)。
