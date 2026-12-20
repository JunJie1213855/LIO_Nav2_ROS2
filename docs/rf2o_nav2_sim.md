# RF2O 单线雷达在线建图导航

在工作空间根目录运行：

```bash
bash scripts/nav2_rf2o_sim.sh
```

等 RViz 显示地图、Nav2 完成激活后，用 Nav2 Goal 在已知空闲区域拖动指定目标和朝向。
系统从空地图开始，移动时持续建图，无需预先保存地图。
脚本将各组件放入 tmux 会话 rf2o_nav2。查看日志：
```bash
tmux attach -t rf2o_nav2
```
Ctrl-b n/p 切换窗口，Ctrl-b d 脱离会话。
使用项目统一停止脚本（会关闭项目中其他仿真／导航节点）：
```bash
bash scripts/kill_all.sh
```
预览各窗口启动命令：bash scripts/nav2_rf2o_sim.sh --dry-run。

也可使用组合 launch 在一个终端启动（此方式用 Ctrl+C 停止）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch nav2_planner_bringup nav2_rf2o_sim_launch.py
```

默认使用平地 rf2o_2d.world（test_world 的 1 ms 物理步长版本）、diff_robot_2d_laser_odom，
最大线速度 0.15 m/s、最大角速度 0.4 rad/s。
world_path 可指定其他平地 world 的绝对路径；
gazebo_gui:=false rviz:=false 可用于无界面运行。
坡地会导致二维扫描扫地，不属于这条二维链的验证范围。

数据与 TF：

- Gazebo /scan_raw -> RF2O，RF2O 发布 /odom 和 odom -> base_footprint。
- scan_tf_gate 等待原始扫描时刻的 TF 就绪，原样发布 /scan。
- slam_toolbox 订阅 /scan、查询 TF，发布 /map 和 map -> odom。
- Nav2 订阅在线地图、扫描及里程计，输出 /cmd_vel 驱动 Gazebo。
- robot_state_publisher 维护 base_footprint -> base_link -> laser。
- 全部使用仿真时间；Gazebo 自身里程计位于 /odom_sim。
- 此入口不启动 HGVD、自主探索、AMCL 或独立 map_server。
- 采用 nav2_2d_exploration_params.yaml 的保守底盘参数；
  goal_xy_tolerance 同时覆盖 DWB 与最终目标检查器，默认 0.15 m。

保存地图，在已 source 工作空间的新终端中运行：

```bash
mkdir -p /home/ros/maps
ros2 run nav2_map_server map_saver_cli -f /home/ros/maps/rf2o_2d --ros-args -p use_sim_time:=true
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/ros/maps/rf2o_2d'}"
```

## 联调验证

使用本入口的无界面模式，验证 RF2O 里程计、有效 /map、/scan 和四个 Nav2
服务器 active 后，发送前方 0.8 m 的 NavigateToPose 目标：
返回 SUCCEEDED；物理底盘位移约 0.716 m，处于 0.15 m 目标容差内。
观测到 14 次地图更新、75 帧扫描，全部存在同时间戳的 RF2O 里程计；
控制器输出 95 条非零速度命令。测试实例结束后已关闭。

## 功能归属

| 功能 | 所属包与 launch |
| --- | --- |
| Gazebo 与机器人生成 | get_urdf / get_urdf_launch.py |
| 二维激光里程计 | rf2o_laser_odometry / rf2o_laser_odometry.launch.py |
| 扫描时间戳与 TF 等待 | scan_tf_gate / scan_tf_gate.launch.py |
| 在线建图 | slam_toolbox / online_async_launch.py |
| Nav2 | nav2_planner_bringup / nav2_online_launch.py |
| RViz | nav2_planner_bringup / rf2o_nav2_rviz.launch.py |

scripts/nav2_rf2o_sim.sh 只负责窗口编排、参数传入和启动环境。
nav2_rf2o_sim_launch.py 也只包含上述功能包的公开 launch。
扫描门控实现位于 src/localization/adapters/scan_tf_gate。
脚本在已存在同名会话时拒绝重复启动，避免两个节点争用 TF 或速度话题。

拆分后再次通过 tmux 实例完成端到端验证：Nav2 四个服务器 active，
0.8 m 目标返回 SUCCEEDED，底盘位移约 0.717 m；
78 帧放行扫描全部匹配同时间戳里程计。统一停止入口为 scripts/kill_all.sh。
