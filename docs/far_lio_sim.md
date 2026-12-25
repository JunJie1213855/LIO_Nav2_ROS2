# FAR + LIO 仿真轮廓与绕障修复

## 启动

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/exploration_far_mid360_sim.sh
```

RViz 中使用 Goalpoint 选择目标。红色 polygon_edge 为障碍轮廓边，
青色 visibility_edge 为可见连接；蓝线为尝试式全局规划路径，
不是局部控制器的避障轨迹。FAR 是给定目标导航，这个入口不自动选择探索目标。

## 修复

- 仅在此脚本中覆盖 FAST-LIO 的 publish.dense_publish_en=true，
  关闭累计 PCD 保存；未添加 ring/time 转换，也未改变 LIO 线数和外参。
- 每个 tmux 窗口显式设置 RMW_IMPLEMENTATION，避免既有 tmux 服务忽略脚本环境。
- far_planner_lio.launch.py 使用专用 config/lio_sim.yaml，
  vehicle_height=0.0；保留上游 default.yaml。
- 这里 vehicle_height 是输入里程计参考点到地面的偏移。
  /odom 的 child 是 base_footprint，z 约为地面高度，因此不能使用
  CMU 传感器里程计的 0.75 m 偏移。
  MapHandler::TraversableAnalysis 使用
  abs(ground_z - robot_z + vehicle_height) <= height_voxel_dim
  初始化可通行地面；原偏移导致地面初始化失败，
  后续 IsOnTerrainConnect 的地面支持检查拒绝轮廓连接。
- RViz 打开 visibility_edge；原 polygon_edge 本已开启，红线缺失不是显示开关问题。

## 2026-12-15 实测

仅开启 dense 后，一帧约 1.1 万点，但 polygon_edge/global_contour 仍为 0。
修正 FAR 高度后采到：
- polygon_edge 108 个端点，global_contour 54 个端点；
- 35 个图节点中仅 1 个未稳定确认；
- 发送目标 (0.6567, 10.6407) 后得到 5 个路径顶点，
  经约 (-2.94, 7.64)、(-2.75, 8.88) 的折线路线，
  不再仅将当前位置直连目标；
- 后续样本 polygon_edge 124 个端点，global_contour 62 个端点。

这些数据验证了当前场景轮廓生成和全局折线绕障。
未将局部 VFH 跟踪、任意目标可达性或复杂地形验证视作已完成。
