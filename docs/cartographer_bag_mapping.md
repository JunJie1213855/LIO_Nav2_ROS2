# Cartographer bag → RF2O + slam_toolbox 二维建图

> 本链路的脚本标识是 `2dslam/mapping_rf2o_2dlidar_bag.sh`：输入为 2D LiDAR 的 `horizontal_laser_2d`（MultiEchoLaserScan），经适配后直接二维建图，不是 MID360 三维点云切层投影。

> 若要用 Cartographer 原生 2D 后端建图，见另一脚本 `scripts/2dslam/mapping_carto_2dlidar_bag.sh` 与
> [Cartographer 版说明](cartographer_carto_bag.md)。本文只描述 RF2O + slam_toolbox 流程。

本文记录 `2dslam/mapping_rf2o_2dlidar_bag.sh` 的输入适配、启动方式、实际运行结果与已知注意事项。
目标数据集：`D:\dataset\SLAM\cartographer`（WSL 中为 `/mnt/d/dataset/SLAM/cartographer`）。
运行环境：WSL2 Ubuntu 22.04.5 LTS，ROS 2 Humble，工作空间 `/home/ros/rosws/LIO_Nav2_ROS2`。

## 1. 数据集检查结果

| 数据集（目录名） | rosbag2 时长 | 总消息数 | horizontal_laser_2d | 实测水平扫描频率 |
|---|---:|---:|---:|---:|
| b0-2014-07-11-10-58-16 | 149.905 s | 40671 | 5522 | 36.84 Hz |
| b0-2014-07-21-12-42-53 | 244.057 s | 66075 | 8839 | 36.22 Hz |
| b2-2016-04-27-12-31-41 | 881.808 s | 283181 | 32006 | 36.30 Hz |

三个 bag 都是 sqlite3/CDR 格式，话题相同：

| 话题 | 类型 | 消息数（b0-07-11 / b0-07-21 / b2） | 本流程是否使用 |
|---|---|---|---|
| `horizontal_laser_2d` | `sensor_msgs/msg/MultiEchoLaserScan` | 5522 / 8839 / 32006 | 是 |
| `vertical_laser_2d` | `sensor_msgs/msg/MultiEchoLaserScan` | 5559 / 9063 / 30724 | 否（垂直扫描不属于 2D 平面建图） |
| `imu` | `sensor_msgs/msg/Imu` | 29590 / 48173 / 220451 | 否（RF2O 为纯激光里程计） |

水平扫描共同参数（逐条消息统计确认）：

- `frame_id = horizontal_laser_link`，`header.stamp` 与 bag 记录时间完全一致。
- 每帧 1079 个波束；`angle_min=-2.351831198`、`angle_max=+2.351831198`（约 270°）、
  `angle_increment=0.004363323 rad`（0.25°）；`range_min=0.023 m`、`range_max=60.0 m`。
- 每个波束有 1~2 个回波（少数 3 个）；`b2` 中还存在 77 个完全没有回波的波束实例。
- 首个回波全部为有限正值；其中 `5.3%`（b0-07-11）、`4.0%`（b0-07-21）、`5.6%`（b2）
  恰好等于 `range_max=60.0 m`，这是 SICK 扫描器的无回波/超量程哨兵值。

## 2. 数据流与对仿真流程的复用

```text
ros2 bag play <bag> --clock --topics horizontal_laser_2d
  │
  ├─ /clock ────────────────────────────────► 所有节点 use_sim_time:=true
  └─ /horizontal_laser_2d (MultiEchoLaserScan)
        └─ multi_echo_to_laser_scan (取 echo_index=0)
              └─► /scan_raw (LaserScan，保留原时间戳/frame/角度/量程)
                    ├─► RF2O ─► /odom + TF odom → base_footprint
                    └─► scan_tf_gate ─► /scan ─► slam_toolbox
                                                     ├─► /map (OccupancyGrid)
                                                     └─► TF map → odom
base_footprint ──(static TF, 0 0 0.26)──► horizontal_laser_link
/map、/scan、TF ──► RViz (rviz2_bag)
```

和 `2dslam/mapping_rf2o_2dlidar_sim.sh` 一样使用 tmux 分窗口启动、同一个 RF2O launch、同一个
`scan_tf_gate.launch.py`、同一个 `slam_toolbox_2d_params.yaml` 与 `online_async_launch.py`。
**没有修改任何现有脚本/参数/算法源码**，只新增下面的适配包和启动脚本。

与仿真版的差异：

- 不启动 Gazebo、`robot_state_publisher`、Nav2、HGVD（离线建图不需要移动执行）。
- 用静态 TF `base_footprint -> horizontal_laser_link` 代替仿真 URDF 的
  `base_footprint -> base_link -> laser`（x=y=0，z=0.26 m，平面运动不受 z 影响）。
- `/scan_raw` 由 bag 的 `MultiEchoLaserScan` 适配得到，而不是 Gazebo 直接发布。

### 为什么需要回波适配器

1. RF2O 与 slam_toolbox 订阅 `sensor_msgs/LaserScan`，而 bag 的水平扫描是
   `sensor_msgs/MultiEchoLaserScan`。
2. 适配器默认取每个波束的首个回波，保留原 header 时间戳、frame、角度与量程。
3. 对缺失回波、非有限值、`< range_min`、`> range_max` 以及 `>= range_max`（60 m 哨兵）
   统一输出 **0.0**。原因是本仓库 RF2O 的 `findNullPoints()` 只判断 range 是否等于 `0.f`，
   并不检查 `isfinite`；若按 LaserScan 惯例输出 `+inf`，会被 RF2O 当成有效距离并破坏梯度。
   slam_toolbox/RViz 同样会忽略 `0.0`。
4. 回波编号可通过 `echo_index:=N` 调整，默认 0；`drop_at_range_max:=false`
   可保留恰好等于 `range_max` 的值（launch 参数，主脚本默认传 true）。

## 3. 新增文件

WSL 工作空间内：

| 文件 | 作用 |
|---|---|
| `scripts/2dslam/mapping_rf2o_2dlidar_bag.sh` | 主启动脚本：校验 bag、tmux 编排 BagInput/RF2O/ScanTF/SLAM/RViz/Bag 六个窗口 |
| `scripts/helper/mapping_rf2o_2dlidar_bag_play_and_save.sh` | Bag 窗口助手：`ros2 bag play --clock`，正常结束后调用 `map_saver_cli` 保存地图 |
| `src/tools/cartographer_bag_tools/` | 新 ROS 2 包 `cartographer_bag_tools` |
| `…/cartographer_bag_tools/scripts/multi_echo_to_laser_scan.py` | 多回波 → LaserScan 适配节点 |
| `…/cartographer_bag_tools/launch/bag_laser_input.launch.py` | 启动适配节点 + 静态 TF |
| `…/cartographer_bag_tools/rviz/cartographer_bag.rviz` | Map + Scan + TF 的 RViz 配置（无机器人模型） |
| `docs/cartographer_bag_mapping.md` | 本文档 |

首次使用（或改动适配包后）仅需编译新包：

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
colcon build --packages-select cartographer_bag_tools
source install/setup.bash
```

## 4. 用法

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2

# 启动第一个数据集（非阻塞：创建 tmux 会话后返回，bag 在后台按 rate 回放）
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh b0-2014-07-11-10-58-16

# 查看各节点日志：Ctrl-b n/p 切换窗口，Ctrl-b d 脱离；Bag 窗口回放结束后会自动保存地图
tmux attach -t mapping_rf2o_bag

# 结束后（RViz 仍保留最终地图供查看）只关闭本脚本的 tmux 会话
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh --stop

# 也可传绝对路径与参数
bash scripts/2dslam/mapping_rf2o_2dlidar_bag.sh /mnt/d/dataset/SLAM/cartographer/b2-2016-04-27-12-31-41 \
  rate:=1.0 rviz:=true save_map:=true
```

主脚本沿用 `2dslam/mapping_rf2o_2dlidar_sim.sh` 的 `key:=value` 风格：

| 参数 | 默认 | 说明 |
|---|---|---|
| 第一个位置参数 / `bag:=` | 无（必填） | `$DATASET_ROOT` 下的目录名，或任意 bag 绝对路径 |
| `rate:=` | `1.0` | `ros2 bag play --rate` |
| `rviz:=` | `true` | 是否启动 RViz；无显示/批处理可设 `false` |
| `save_map:=` | `true` | 回放退出码为 0 后，等待 3 s 再调用 `map_saver_cli -t /map -f <run_dir>/map --mode trinary` |
| `echo_index:=` | `0` | 取每个波束的第几个回波 |
| `delay:=` | `8.0` | `ros2 bag play --delay`，回放前等待节点发现/RViz 初始化 |
| `start_offset:=` | 空 | 从 bag 的指定秒偏移开始（预览/调试） |
| `run_dir:=` | `output/cartographer_bag/<bag 名>` | 日志、地图、退出标记目录 |
| `--dry-run` | — | 只打印 tmux 各窗口将执行的命令 |
| `--stop` | — | 仅 `tmux kill-session -t mapping_rf2o_bag`，不会像 `helper/kill_all.sh` 那样清理其它 ROS 进程 |
| `-h` / `--help` | — | 打印脚本头部用法 |

一次运行的产物（默认目录 `output/cartographer_bag/<bag 名>/`）：

```text
logs/BagInput.log  logs/RF2O.log  logs/ScanTF.log  logs/SLAM.log  logs/RViz.log  logs/Bag.log
map.pgm  map.yaml          # 最终 /map（slam_toolbox 实时 OccupancyGrid，trinary，0.05 m/格）
playback.exit              # ros2 bag play 退出码；0=正常回放完
map_saver.exit             # map_saver_cli 退出码；0=地图保存成功
run_info.txt               # bag 路径、rate、echo_index、delay、开始时间等
```

## 5. 实际运行与验证

运行顺序（同一时间只运行一个 `mapping_rf2o_bag` 会话，均 `rate:=1.0 rviz:=true save_map:=true`）：

1. `b0-2014-07-11-10-58-16`（`delay:=4.0`，约 2.5 min）
2. `b0-2014-07-21-12-42-53`（`delay:=4.0`，约 4 min）
3. `b2-2016-04-27-12-31-41`（默认 `delay:=8.0`，约 15 min）

结果汇总（原始日志与地图见 `output/cartographer_bag/<bag>/`，并已复制到任务工作区
`cartographer_bag_results/<bag>/`）：

| 数据集 | 回放退出 | 地图保存退出 | 地图 PGM 像素（宽×高） | 地图范围（约） | 占据 / 空闲 / 未知 | RF2O 处理帧数 | RF2O 平均耗时 | SLAM ERROR |
|---|---:|---:|---|---|---|---:|---:|---:|
| b0-2014-07-11-10-58-16 | 0 | 0 | 1144×1559 | 57.2 m × 78.0 m | 1.74% / 25.16% / 73.10% | 5504 | 0.374 ms | 0 |
| b0-2014-07-21-12-42-53 | 0 | 0 | 1608×1130 | 80.4 m × 56.5 m | 1.87% / 24.20% / 73.92% | 8791 | 0.361 ms | 0 |
| b2-2016-04-27-12-31-41 | 0 | 0 | 3250×2628 | 162.5 m × 131.4 m | 1.60% / 23.27% / 75.13% | 31952 | 0.365 ms | 0 |

回放/节点级核对（第一轮运行中在线查询，后两轮日志同构）：

- `/horizontal_laser_2d` 1 个 publisher、1 个 subscriber；`/scan_raw` 为 `sensor_msgs/msg/LaserScan`，1 个 publisher、2 个 subscriber（RF2O、ScanTF）；`/scan` 1 个 publisher、2 个 subscriber（slam_toolbox、RViz）；`/odom` 为 `nav_msgs/msg/Odometry`；`/map` 为 `nav_msgs/msg/OccupancyGrid`。
- `/scan` 在线实测约 **36.6 Hz**，与输入水平扫描一致；`/scan_raw` 与 `/scan` 的 header 保持 bag 原始采集时间戳。
- `static_transform_publisher` 输出 `base_footprint → horizontal_laser_link`，平移 (0, 0, 0.26)，姿态单位四元数。
- RF2O 日志发布 `Robot-base odom [x,y,yaw]` 与 `/odom` 一致；slam_toolbox 日志无 ERROR，仅有 Ceres
  `num_threads: 50 exceeds maximum ... 16` 的线程上限提示（被自动限制到 16，不影响结果）以及启动时
  `/clock` 从 0 跳到 bag 时间导致的一次 `Detected jump back in time` 提示。
- 全部三轮 `playback.exit=0`、`map_saver.exit=0`；`--stop` 后 `ros2 node list --no-daemon` 为空，无残留进程。

各轮计数与启动损耗（如实记录）：

| 数据集 | bag 水平帧数 | 适配器最终收到 | ScanTF released / expired | RF2O 处理帧数 |
|---|---:|---:|---|---:|
| b0-2014-07-11-10-58-16 | 5522 | 5505 | 5504 / 1 | 5504 |
| b0-2014-07-21-12-42-53 | 8839 | 8799 | 8798 / 1 | 8791 |
| b2-2016-04-27-12-31-41 | 32006 | 31959 | 31951 / 1 | 31952 |

- `expired/overflow=1` 是预期行为：RF2O 在第一帧初始化，从第二帧起才发布 `odom→base_footprint`，
  因此第一帧在 ScanTF 中等待 1 s 无对应时刻的里程计 TF 后被丢弃。
- 适配器计数比 bag 原始帧数少 17（第一轮）/ 40（第二轮）/ 47（第三轮），发生在 DDS 发现/RViz 初始化
  期间的开头约 0.5~1 s；之后稳定为约 36 Hz。第二轮 RF2O 的 best-effort 深度 1 订阅在个别繁忙时刻
  还略过了 7 帧；第三轮 `/scan_raw` 到 ScanTF 丢 7 帧、到 RF2O 约丢 6 帧（两个订阅者独立统计略有差异）。
  这些损耗不影响地图整体完整性；如需逐帧无损回放，可尝试增大 `delay`、关闭 RViz，或先 `--start-paused` 再恢复。
- 地图是 slam_toolbox 实时 `/map` 的最终快照（`map_saver` 在回放结束后等待 3 s 保存）。本流程没有把
  SLAM 图导出为 Cartographer `.pbstream`；使用的算法就是 RF2O + slam_toolbox，而不是 Cartographer 后端。

## 6. 地图预览与质量说明

- `b0-2014-07-11-10-58-16`：轮廓清晰，能辨认长廊、房间、圆形展台；无大面积重影。
- `b0-2014-07-21-12-42-53`：覆盖范围更大（80.4 m × 56.5 m），主体结构连贯；右侧/顶部边缘可见少量
  动态物体或玻璃反射造成的长条状 ray 痕迹，属于原始 RF2O + slam_toolbox 结果，未针对单个数据集调参。
- `b2-2016-04-27-12-31-41`：覆盖 162.5 m × 131.4 m，能看出多个展区/翼楼与圆形展台；但 15 分钟长轨迹的
  累计漂移和重影明显，部分区域（尤其左上翼）墙面有叠加/模糊，边缘也有动态物体或反射的射线痕迹。
  这是未针对该数据集调参的原始 RF2O + slam_toolbox 结果，可作为“能完整跑通”的基线，不代表 Cartographer
  原论文的离线精度。
- 预览图 `cartographer_bag_results/<bag>/map_preview.png` 由保存的 `map.pgm` 直接渲染：
  黑色=占据(0)、白色=空闲(254)、灰色=未知(205)。`map.yaml` 与 `map.pgm` 可直接被 Nav2 map_server 读取。

## 7. 已知提示与处理

| 现象 | 原因 / 处理 |
|---|---|
| `/clock` 出现 `Detected jump back in time. Clearing TF buffer.`、RViz `Resetting RViz` | 节点先以时间 0 启动，`ros2 bag play --clock` 开始后跳到 2014/2016 时间；只发生一次，之后正常 |
| `Ceres ... num_threads: 50 exceeds maximum ... 16` | slam_toolbox 内部配置线程数大于 Ceres 编译上限，自动截到 16；非错误 |
| RViz 日志有 1 条 `Vertex Program ... GLSL link result : active samplers with a different type ...` | 本 WSLg 软件 OpenGL 驱动的 RViz Map 着色器提示；进程持续运行，`/map` 与保存出的地图均正常，不影响建图 |
| 第三轮 RViz 日志另有 2 条 `Lookup would require extrapolation into the past ... horizontal_laser_link to map` | 仅 RViz 的扫描显示变换查表偶尔早于 `map→odom` 可用时刻；SLAM 节点无 ERROR、地图正常保存。前两轮无此提示 |
| 第一批扫描没有进入 `/scan_raw` | DDS 发现/节点初始化期间的 best-effort 丢帧；主脚本默认 `delay:=8.0` 已比最初两轮的 4.0 s 更宽裕，详情见上表 |
| `helper/kill_all.sh` 可清理本会话 | 它从 `scripts/*.sh` 动态提取 `SESSION=mapping_rf2o_bag`；更方便的是 `2dslam/mapping_rf2o_2dlidar_bag.sh --stop`，只停自己 |
