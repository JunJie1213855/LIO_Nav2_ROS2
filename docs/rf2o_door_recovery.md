# RF2O 门口脱困调试与运行

## 已修正的问题

1. Humble 的 behavior_server 使用 global_frame 查询机器人位姿。原来填 map，而局部碰撞地图是 odom；现在行为节点 global_frame 改为 odom。全局规划仍使用 map。
2. 核对实际 chassis 碰撞盒为 0.22 × 0.18 m，Nav2 footprint 与其一致，并外扩 0.01 m。原卡住状态局部地图有 4 个致命栅格中心落在发布轮廓内。局部地图改为 0.025 m 分辨率，只使用实时 obstacle_layer 和 inflation_layer，避免局部叠加 SLAM 历史静态障碍；全局地图保留 static_layer。
3. 激光最小量程由 0.12 m 恢复为 0.05 m。更关键的是 Gazebo 固定关节合并后产生了车尾自回波（转换回车体坐标恰好 x=-0.11 m）。laser_joint 增加 preserveFixedJoint，转换后的 SDF 将传感器留在独立 laser link；在原位置复测后，车尾伪点消失。最终仍使用 CPU ray，噪声标准差 0.01，雷达安装高度沿用 0.20 m。
4. 默认跟踪控制器改为 Regulated Pure Pursuit，保留碰撞检测、5 cm 到达容差及 velocity_smoother。此前 DWB 在距目标约 6 cm 处出现评分停滞。当前默认控制器不发布 DWB 的 /evaluation；此前评分抓取文件仅供历史排查。

## 碰撞检查恢复

HGVD 使用 Nav2 BackUp / DriveOnHeading / Spin 动作，不直接发布脱困速度。依次尝试后退、前进、左转后退让、右转后退让；每次平移后重新检查净距，改善不足 2 cm 就换策略，避免沿墙无限后退。已知占用或未知的机器人中心位置不会盲目恢复。

参数在 src/planning/exploration/hgvd-exploration/config/hgvd_lio_sim.yaml：净距 0.30 m，退让 0.15 m，速度 0.03 m/s，转角 0.15 rad，每轮最多 10 次，失败后等待 30 s。Nav2 Spin 最大速度 0.15 rad/s；所有动作保留碰撞检查。拒绝动作后停止并换策略属于预期行为，不能保证任意已经物理穿墙的初始位姿都能恢复。

## 复现与验证

世界 office_cpr，Gazebo 原卡住位姿 x=3.82684、y=-0.100495、yaw=-3.13044。

真实动作组合测试（同一门口，起点偏差约 2.3 cm）：后退 0.05 m → 转向 0.15 rad → 后退 0.15 m → 后退 0.15 m，4 个动作全部成功，实际净位移 0.3796 m；碰撞检查全程开启。

自动恢复也从原始位姿复现：早期不安全动作被拒绝，随后后退成功并恢复 HGVD 导航。最终 RPP 完整栈观测 180 秒：从上述精确位姿自动脱困，完成首个导航目标；实际累计行驶 4.9095 m、起终点净位移 0.9554 m。期间有一次目标取消后重新选点，未将后续全部探索视为验证完成。/cmd_vel 的相邻采样最大线速度变化约 0.0113 m/s、角速度变化约 0.0361 rad/s（是采样差值，不代表加速度上界）。结果另存 log/door_recovery/door_rpp_full.json 和运行日志。

HGVD 的 14 项测试通过，覆盖转向后退让、净距不增长、转向受阻、尝试耗尽、占用起点与目标保持。另有 Nav2 契约测试覆盖 Humble 坐标系、真实车体轮廓、独立激光 link、RPP 碰撞检测。

## 运行

已在本工作空间编译，普通建图及探索：

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
```

复现原门口：

```bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr \
  spawn_x:=3.82684 spawn_y:=-0.100495 spawn_yaw:=-3.13044
```

默认开启 Gazebo、RViz、RF2O、ScanTF、slam_toolbox、Nav2、velocity_smoother 和 HGVD。

停止：`bash scripts/helper/kill_all.sh -f`。测试证据位于 log/door_recovery/，该目录被 Git 忽略。
