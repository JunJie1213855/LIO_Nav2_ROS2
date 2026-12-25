# 单线雷达稳定建图仿真

在 WSL Ubuntu 22.04 中运行：

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch nav2_planner_bringup mapping_2d_launch.py estimator:=srf
# 切换算法前 Ctrl+C 停止整套节点，再用 estimator:=rf2o 启动。
```

默认打开 Gazebo、RViz 和 GUI 遥控器。关闭界面可传
`gazebo_gui:=false rviz:=false teleop:=false`。

## 模型与物理

使用 diff_robot_2d_laser_odom.urdf 和专用 test_world_2d_stable.world。
专用场景将积分步长设为 1 ms，原 test_world.world 保留。
两驱动轮后移 4 cm，与一个低摩擦前支撑球形成包围重心的三点支撑，后支撑球仅保留外观；
支撑球最低点与轮底齐平。降低车体重心、驱动力矩与轮加速度，
设置轮地接触刚度和阻尼，减少非平面运动。
雷达扫描平面位于 base_link 上方 0.25 m（名义离地约 0.31 m），
外壳低于扫描平面，盲区为 0.25 m。该模型用于平地二维建图，
不适用于坡地或越障的严格运动仿真；不包含运动畸变补偿。

## 时间与 TF

- Gazebo 发布 /scan_raw；RF2O 或 SRF 直接订阅它。
- 估计器按扫描时间戳发布 /odom 与 odom -> base_footprint TF。
- scan_tf_gate 查询原始扫描时间戳对应的 odom -> laser TF，
  就绪后原样发布到 /scan，供 slam_toolbox 和 RViz 使用。
- 未获得 TF 的扫描最多等待 1 秒、最多缓存 20 帧；过期后丢弃，
  不改写时间戳、不使用最新位姿冒充历史位姿。
- slam_toolbox 的 TF 队列为 10，transform_timeout 为 0.5 秒，
  吸收不同订阅者之间的短暂到达顺序差异。
- RF2O 改为收到扫描即处理，保留 freq 参数兼容旧命令，
  该参数不再控制处理频率。
- Gazebo 底盘里程计位于 /odom_sim，不发布 odom TF。
- 不要并行启动第二套仿真或第二个 odom -> base_footprint 发布者。

启动最初一帧仅用于里程计初始化，没有对应动态 TF，可能计入
scan_tf_gate 的 expired/overflow；运行后持续增加则需检查上游估计器。

保存栅格地图和定位位姿图：

```bash
mkdir -p /home/ros/maps
ros2 run nav2_map_server map_saver_cli -f /home/ros/maps/indoor_2d --ros-args -p use_sim_time:=true
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/ros/maps/indoor_2d'}"
```

WSL 镜像网络可能将 127.0.0.1 路由到 Windows，不能假定 Linux lo 上的 DDS 单播可用。本入口使用 Cyclone DDS 的正常接口发现，不强制回环接口。

## 本机验证（2026-12-15）

完成构建、Python 语法和 git diff 检查；RF2O 原有合成扫描回归测试通过。
扫描门控专项测试确认：TF 到达前不放行、保留 header 与测量值、
对应 TF 缺失时超时丢弃。无界面 Gazebo 分别测试静止、直行与转弯：

| 后端 | 原始扫描 | 放行扫描 | 与里程计时间戳完全一致 | 地图更新 | 最大 roll/pitch 分量 |
| --- | ---: | ---: | ---: | ---: | ---: |
| SRF HYBRID | 149 | 146 | 146 | 34 | 0.2443° |
| RF2O | 281 | 279 | 279 | 66 | 0.2626° |

两轮测试中，探针收到已放行扫描时均能查询对应时间戳的 odom -> laser TF，
运行日志未出现 queue is full。启动初始化帧无 TF，门控会过期丢弃；
测试结束瞬间也可能尚有上游扫描未被门控转发。
这些是当前平地、0.12 m/s 直行与 0.3 rad/s 转弯的验证结果，
不代表任意速度、碰撞或坡地都不会出现俯仰。

## 一键自主探索建图：激光里程计 + SLAM + Nav2 + HGVD

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
./scripts/2dslam/exploration_hgvd_2dlidar_sim.sh srf
# 或退出后切换：
./scripts/2dslam/exploration_hgvd_2dlidar_sim.sh rf2o
```

统一入口 exploration_2d_launch.py 从空地图开始，不加载先验地图，
并行启动 Gazebo、扫描时间戳门控、slam_toolbox、Nav2 生命周期管理和 HGVD。
HGVD 在地图、TF 和 NavigateToPose 动作服务就绪后自主派发目标。
默认只打开一个合并 RViz，不启动遥控器，避免手动与自主速度命令冲突。

专用 Nav2 参数位于 config/nav2_2d_exploration_params.yaml：
最大线速度 0.15 m/s、角速度 0.4 rad/s，使用保守加减速度；
全局代价地图持续订阅在线 /map，不启动 AMCL 或 map_server。
Nav2 的 use_sim_time 显式传入所有服务器。
正常退出整个启动终端用 Ctrl+C。

如需无界面验证：

```bash
./scripts/2dslam/exploration_hgvd_2dlidar_sim.sh srf gazebo_gui:=false rviz:=false
```

统一入口 SRF 无界面联调：65 秒观测获得 118 次地图更新、81 次 HGVD 拓扑更新、959 条非零速度命令，最大位移约 4.18 米，NavigateToPose 包含成功状态。地图更新和 HGVD 重选目标也会触发目标取消。
