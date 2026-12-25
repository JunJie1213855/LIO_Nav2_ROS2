# RF2O 建图与已有地图导航

## 建图阶段（HGVD 自动探索）

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh
# 只建图、手动发送目标：追加 hgvd:=false
# 更换平地场景：追加 world_path:=/absolute/file.world
```

单个脚本直接创建 Gazebo、RF2O、ScanTF、SLAM、Nav2、HGVD 和 RViz 窗口。
slam_toolbox 发布 /map 和 map→odom；HGVD 向 Nav2 派发探索目标。
此时 Nav2 是探索建图的移动执行器，地图持续更新。

地图保存（在 source 后的新终端）：

```bash
mkdir -p /home/ros/maps
ros2 run nav2_map_server map_saver_cli -f /home/ros/maps/rf2o_map --ros-args -p use_sim_time:=true
bash scripts/helper/kill_all.sh
```

## 已有地图导航阶段

```bash
bash scripts/2dslam/nav2_rf2o_2dlidar_sim.sh map:=/home/ros/maps/rf2o_map.yaml
```

必须使用与地图对应的 world。此脚本启动 Gazebo、RF2O、ScanTF、
nav2_bringup/localization_launch.py（map_server、AMCL、定位生命周期管理器）和 Nav2。
RViz 先用 2D Pose Estimate 给出机器人在已保存地图中的大致位置，再用 Nav2 Goal。
不启动 slam_toolbox 或 HGVD，静态地图由 map_server 加载，
AMCL 根据激光和地图定位，独占发布 map→odom。
RF2O 在两种模式下都独占发布 odom→base_footprint。

独立 launch：mapping_rf2o_sim.launch.py、nav_rf2o_sim.launch.py。
地图参数 map:= 对导航是必填参数。
脚本 --dry-run 可预览各功能窗口，--stop 转交统一清理脚本。

## 停止与日志

```bash
bash scripts/helper/kill_all.sh
tmux attach -t mapping_rf2o
tmux attach -t nav_rf2o
```

两个 sh 都是完整的窗口编排文件，没有探索专用 sh 包装层。
算法和配置仍由所属功能包的 launch 管理。

## 联调记录

- RF2O + slam_toolbox + HGVD：观测到 99 次有效地图、74 次拓扑更新、
  719 条非零速度命令，底盘最大位移约 4.94 m。
- 独立建图保存 /tmp/rf2o_modes_map.yaml 后关闭全部建图节点，再由导航脚本加载。
- AMCL 与四个 Nav2 服务器均 active，收到 12 次 AMCL 定位；
  没有 slam_toolbox/HGVD 运行，前方 0.8 m 目标返回 SUCCEEDED，
  底盘位移约 0.677 m，位于 0.15 m 目标容差内。
- 测试实例均已通过 helper/kill_all.sh 关闭。
