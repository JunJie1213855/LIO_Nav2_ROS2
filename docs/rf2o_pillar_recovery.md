> 后续门口复现修正、当前 RPP 控制器和恢复参数见 [门口脱困调试](rf2o_door_recovery.md)。本文保留此前 DWB/柱子测试记录，运行配置以新文档和 YAML 为准。

# RF2O / HGVD 柱边停靠与恢复

## 配置与职责

- Nav2 `general_goal_checker.xy_goal_tolerance=0.05`，DWB 的
  `FollowPath.xy_goal_tolerance` 由 launch 同步覆盖为 0.05。
- RF2O 建图/导航脚本、组合 launch 的默认到达容差统一为 0.05，避免脚本
  继续用旧的 0.15 覆盖 YAML。
- HGVD `obstacle_clearance_m=0.30`，减少允许到达的位置侵入规划安全边界。
- Nav2 footprint 对齐 URDF 的 0.22 × 0.18 m 车体，显式保留 0.01 m padding。
  车轮/万向轮在该轮廓内，原先额外加大的 0.30 × 0.24 m 轮廓会使柱边起点
  自身已处于碰撞区。ObstacleFootprint、膨胀层和 Nav2 行为碰撞检查均保留。

## 恢复状态机

仅在当前地图格已知空闲、但无法满足 HGVD 净距时启用：

1. 如有本节点派发的导航目标，先取消并等结果返回。
2. 等待 behavior_server 生命周期为 active，再请求 Nav2 BackUp。
3. 每次移动 0.15 m，速度 0.03 m/s；失败后切换 DriveOnHeading / BackUp。
4. 成功后等待地图更新，重新判断净距；恢复到可通行区即继续探索。
5. 每轮最多 4 次尝试，失败后冷却 30 s。动作超时先请求取消，确认结束前
   不发新导航目标。当前格为障碍、不可恢复的未知区或地图外时，不请求恢复。

HGVD 不发布速度，不清空地图强行脱困。速度仍由 Nav2 行为服务器经过
velocity_smoother 发给 Gazebo。碰撞检查拒绝动作时会保持停止。

参数位于 HGVD 的 `config/hgvd_lio_sim.yaml`：

```yaml
obstacle_clearance_m: 0.30
near_obstacle_recovery: true
recovery_distance_m: 0.15
recovery_speed_mps: 0.03
recovery_timeout_s: 10.0
recovery_max_attempts: 4
recovery_cooldown_s: 30.0
```

## 指定柱子的实测

使用原卡住时的 Gazebo 坐标 `(8.29563, 4.05808)`，不通过移动/瞬移现有
小车脱困，而是每轮在该位置重新生成模型，实际执行动作。

| 场景 | 结果 |
| --- | --- |
| yaw=1.88144，原朝向，55 秒 | 首轮碰撞检查拒绝动作后，两次后退各 0.15 m 成功，HGVD 恢复探索；净位移约 0.94 m |
| yaw=5.02303265，反向，50 秒 | 四次直线恢复被碰撞检查拒绝；地图稳定后起点重新可通行，正常导航恢复，净位移约 1.49 m。不能将此项归为前进恢复成功 |
| 从 `(8.29563, 3.40)` 朝柱子方向导航 0.35 m | Nav2 成功，最终到达误差约 0.0296 m，最近障碍格中心距离约 0.335 m |

新增 ROS action 测试验证后退成功、后退失败后前进、障碍起点不移动、
两次失败后停止重试进入冷却；原地图扩容/目标失效回归及 6 项规划器测试均通过。
真实碰撞检查失败时不保证所有朝向都能自动脱困。

原始测量与运行日志保存在 `log/pillar_recovery/`。

## 启动与复现

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
source install/setup.bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
```

直接复现原柱边起点（每次运行前先用 `bash scripts/helper/kill_all.sh` 停止上一轮）：

```bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr \
  spawn_x:=8.29563 spawn_y:=4.05808 spawn_yaw:=1.88144
```

无图形验证可追加 `gazebo_gui:=false rviz:=false`。
