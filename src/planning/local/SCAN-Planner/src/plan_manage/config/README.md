# SCAN-Planner 参数说明

本文对应本目录当前 YAML 和规划、控制代码。距离单位为 m，时间为 s，角度为 rad；速度、加速度分别使用 m/s、m/s²，角速度、角加速度使用 rad/s、rad/s²。表中数值是配置文件值，最终运行值还取决于启动文件的覆盖。

## 1. 配置文件与加载规则

| 文件 | 节点/用途 |
| --- | --- |
| [controllers.yaml](controllers.yaml) | 三种轨迹控制器的参数；只对实际启动且名称匹配的节点生效 |
| [planner.yaml](planner.yaml) | `scan_planner_node` 的状态机、地图、轨迹生成和优化参数 |
| [keypoints.example.yaml](keypoints.example.yaml) | `scan_planner_node` 的预设关键点序列示例 |
| [car_lio.yaml](car_lio.yaml) | 小车 LIO 场景覆盖项，同时作用于规划器和小车控制器 |

YAML 的顶层名称必须匹配节点名，参数写在 `ros__parameters` 下。后加载的配置和启动文件中的同名参数覆盖先加载的值。

- `run.launch.py`：规划器按 `planner.yaml → keypoints_file（若提供）→ 启动参数覆盖` 加载；控制器读取 `controllers.yaml`。默认接入外部 `/LIO/*` 数据。
- `scan_planner_lio_launch.py`：读取基础规划器、控制器配置，并覆盖时钟、输入点云约定等参数；通过 `controller_type` 选择控制器。该入口没有 `keypoints_file` 参数。
- `scan_planner_car_lio_launch.py`：规划器按 `planner.yaml → car_lio.yaml → 时钟参数` 加载；控制器按 `controllers.yaml → car_lio.yaml → 时钟参数` 加载。

这些配置的修改应在节点重启后验证；当前代码没有统一的动态调参更新机制。`ros2 launch` 使用安装目录，修改源码配置后需重新构建对应包并重新 source。可通过 `ros2 param get /scan_planner_node manager.max_vel` 查询运行值。

`use_sim_time` 使用 ROS 时钟：仿真/回放设为 `true` 并确保外部发布 `/clock`，实机通常为 `false`。这不会启动仿真器。

## 2. 控制器：controllers.yaml

三个顶层节点参数组分别对应不同可执行程序，不会同时生效。它们跟踪规划器的 `planning/bspline`；避障主要由规划地图和轨迹碰撞检测完成，以下参数并非独立激光雷达停车阈值。

### 2.1 通用闭环控制器 closed_loop_controller

采用轨迹速度前馈叠加位置比例反馈，转换到车体系后输出 `cmd_vel`。航向误差较大时暂停轨迹时间推进并原地转向。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `use_sim_time` | true | 使用仿真/回放时钟；可能被 launch 覆盖 |
| `time_forward` | 0.8 | 估计期望朝向时向轨迹未来查看的时间；不是小车控制器的空间前视距离 |
| `heading_error_threshold` | 0.8 | 航向误差超过此值时先停止平移、调整方向；约 46° |
| `kp_pos` | 0.8 | 位置误差到速度修正的比例增益，量纲约为 1/s；过大可能振荡 |
| `kp_yaw` | 1.5 | 航向误差到角速度的比例增益，量纲约为 1/s |
| `max_vx` | 0.75 | 车体系前后方向速度幅值上限 |
| `max_vy` | 0.0 | 车体系横向速度幅值上限；0 禁止横移，适合差速车，但并不使本控制器自动具备完整的非完整约束跟踪能力 |
| `max_vyaw` | 1.0 | 转向角速度幅值上限；本控制器还硬限制其不超过 1.0 |
| `finish_dist` | 0.15 | 轨迹时间已到终点后，XY 位置误差小于此值才输出全零速度 |

### 2.2 小车闭环控制器 closed_loop_controller_car

采用路径投影、弧长进度和 Pure Pursuit 跟踪，输出前进线速度及转向角速度，不输出横移速度。通过执行进度反馈帮助规划器区分“时间过去了”和“小车实际走到了”。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `use_sim_time` | true | ROS 时钟来源 |
| `odom_frame` | odom | 期望的里程计 `header.frame_id`，也是进度消息使用的坐标系；不匹配的里程计会被拒绝，不负责自动 TF 转换 |
| `max_vx` | 0.5 | 最大前进速度，实际还受曲率、误差、减速和加速度约束限制 |
| `max_vyaw` | 1.0 | 最大转向角速度 |
| `max_accel` | 0.5 | 前进速度增加速率上限；异常输入、原地转向或停车分支可直接清零，不保证所有停车都按此平滑 |
| `max_decel` | 0.8 | 正常跟踪中的减速速率参数，也用于终点制动速度计算 |
| `max_yaw_accel` | 2.0 | 正常跟踪/转向时角速度变化率上限 |
| `max_lateral_accel` | 0.4 | 转弯横向加速度限制，通过 `v ≤ sqrt(max_lateral_accel / abs(curvature))` 降低弯道速度 |
| `lookahead_min` | 0.25 | 最小空间前视距离 |
| `lookahead_max` | 0.6 | 最大空间前视距离 |
| `lookahead_time` | 0.6 | 随上一周期速度增加前视距离的时间系数 |
| `rotate_enter` | 0.7 | 前视目标方向误差超过此值时进入原地转向，约 40° |
| `rotate_exit` | 0.25 | 原地转向后误差降到此值以内才恢复跟踪，约 14°；形成滞回，避免频繁切换 |
| `kp_rotate` | 1.5 | 原地转向时的航向比例增益 |
| `finish_dist` | 0.1 | 终点 XY 距离门槛；正常路径还要求剩余弧长不超过其两倍 |
| `max_tracking_error` | 0.8 | 小车到搜索窗口内路径投影的距离上限；超出则标记跟踪丢失并停车 |
| `progress_search_distance` | 1.0 | 从既有进度向前搜索路径投影的弧长范围；限制交叉路径上的进度跳跃，不是传感器探测距离 |
| `odom_timeout` | 0.5 | 里程计接收时间及消息时间戳的新鲜度门槛；过期则停止输出运动命令 |
| `sample_dt` | 0.03 | 将 B-spline 离散成跟踪路径的采样时间间隔；越小采样越密，计算和存储开销越大；不是控制周期 |

前视距离计算为：

```text
lookahead = clamp(lookahead_min + lookahead_time × 上一周期线速度,
                  lookahead_min, lookahead_max)
```

前视过小容易频繁修正，过大容易切弯。应满足 `0 ≤ rotate_exit < rotate_enter < π/2`、`lookahead_min ≤ lookahead_max`；各限速、距离和超时参数应为正数，`lookahead_time` 可为零。

### 2.3 开环轨迹输出 open_loop_controller

该节点按时间评估 B-spline，发布参考 Odometry，**不根据真实里程计闭环控制 `/cmd_vel`**。适合检查参考轨迹，不能替代实际车辆速度控制器。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `use_sim_time` | false | ROS 时钟来源，可被 launch 覆盖 |
| `frame_id` | world | 输出 Odometry 的参考坐标系 |
| `child_frame_id` | base | 输出 Odometry 的子坐标系；本节点不广播对应 TF |
| `publish_rate` | 100.0 | 参考状态发布频率，Hz |
| `yaw_min_speed` | 0.05 | XY 轨迹速度高于此值时根据速度方向更新 yaw；低速保留先前朝向 |
| `hold_final_position` | true | 轨迹结束后继续发布末端参考位置；false 则停止后续发布 |
| `init_x / init_y / init_z` | -19.0 / 1.0 / 0.3 | 收到轨迹前的初始参考位置，不是 Gazebo 生成位置，也不设置实际机器人位置 |
| `init_yaw` | 0.0 | 初始参考朝向 |

## 3. 规划器：planner.yaml

本文件全部位于 `scan_planner_node.ros__parameters` 下。`use_sim_time: true` 的含义见第一章。

### 3.1 状态机 fsm

| 参数（前缀 `fsm.`） | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `navi_mode` | 1 | 1：接收目标点；2：依次执行预设关键点；3：接收 `initial_path` 全局路径引导 |
| `thresh_replan` | 1.0 | 常规执行分支中，离当前局部轨迹起点不足此距离时暂不触发常规重规划；是距离，不是时间或频率 |
| `thresh_no_replan` | 0.1 | 接近最终目标到此距离以内时抑制常规重规划；不等同于控制器到达判据 |
| `planning_horizon` | 7.5 | 沿全局参考轨迹选择局部目标时使用的空间前视范围 |
| `emergency_time` | 1.0 | 预测碰撞距离当前轨迹进度的时间差小于该值时进入紧急停车处理 |
| `fail_safe` | true | 允许紧急状态在速度足够低等条件满足后尝试恢复规划，不保证一定脱困 |
| `max_replan_fail_count` | 1000 | 连续重规划失败计数上限，达到后执行失败处理；不是循环频率 |
| `prefer_previous_trajectory` | true | 优先用旧轨迹剩余部分作初始化，以减少左右绕行路线反复切换；复用失败仍回退到重新初始化 |

碰撞监测有独立分支，不应把常规重规划距离门槛理解为关闭近距离碰撞检查。

### 3.2 地图尺寸、坐标系与车体模型

下表参数均使用 `grid_map.` 前缀。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `resolution` | 0.1 | 体素边长；减小可提高地图精度，但显著增加内存和更新开销 |
| `sliding_map_size_x/y/z` | 10 / 10 / 5 | 滑动地图三个方向的完整尺寸 |
| `local_update_range_x/y/z` | 5 / 5 / 2.5 | 以传感器射线位置为中心的各轴更新半范围 |
| `map_sliding_en` | true | 是否随机器人移动滑动局部地图 |
| `map_sliding_thresh` | 0.2 | 地图滑动触发位移尺度；内部转换为至少一个体素的阈值 |
| `double_cylinder_radius` | 0.3 | 双圆柱车体模型的半径，也用于障碍膨胀偏移生成；增大更保守 |
| `double_cylinder_offset` | 0.2 | 前、后圆柱中心相对机器人参考点沿朝向的偏移，分别为 `+offset` 和 `-offset` |
| `body_height` | 0.4 | 当前用于 `initial_path` 输入点的 Z 高度补偿；不要理解为直接设置了完整的实体车高或通用地面滤波阈值 |
| `obstacles_inflation_z_up/down` | 0.05 / 0.05 | 障碍体素向上/向下的额外膨胀距离，内部向上取整到体素数 |
| `frame_id` | world | 地图使用的参考坐标系，应与输入数据约定一致 |
| `sliding_map_frame_id` | sliding_map | 滑动地图坐标系名称 |
| `ground_height` | 0.0 | 地图初始化等逻辑使用的地面高度基准；不自动估计地面，也不改变 Gazebo 地形 |
| `sensor_type` | lidar | 传感器输入类型，支持 `lidar` 或 `depth` |
| `cloud_is_world` | true | 点云是否已经在规划地图参考系中；true 避免再次把已配准点云作为传感器局部点云变换 |
| `need_extrinsic` | false | 位姿处理是否需要代码中的外参变换；需结合实际传感器位姿约定核对 |

双圆柱中心分别为 `position ± offset × heading`，几何宽度约为 `2 × radius`，前后总包络长度约为 `2 × (offset + radius)`。此外还存在体素离散和优化避障余量，不能只凭这两个几何尺寸保证通行。

### 3.3 深度相机参数

仅在相关深度处理路径中起作用；使用 LiDAR 时不要把它们当作雷达参数。下表同样使用 `grid_map.` 前缀。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `cx / cy` | 321.0464 / 243.4497 | 相机主点像素坐标 |
| `fx / fy` | 387.2292 / 387.2292 | 相机焦距，像素单位 |
| `depth_filter_maxdist` | 3.0 | 深度过滤的最大距离 |
| `depth_filter_mindist` | 0.3 | 深度过滤的最小距离 |
| `depth_filter_margin` | 1 | 跳过图像边缘的像素宽度 |
| `k_depth_scaling_factor` | 1000.0 | 原始深度数值到米的缩放除数；需与图像编码及数据单位一致 |
| `skip_pixel` | 2 | 图像行、列采样步长；增大可降低计算量，也会漏掉更细的障碍 |

相机内参应使用设备标定值，不能照搬本示例用于不同相机。

### 3.4 占据概率与显示

下表参数使用 `grid_map.` 前缀。概率参数内部转换到 log-odds 域积累，不是每帧直接覆盖概率。

| 参数 | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `p_hit` | 0.85 | 射线终点命中障碍的正向占据更新概率 |
| `p_miss` | 0.30 | 射线经过空闲体素的负向占据更新概率 |
| `p_min / p_max` | 0.12 / 0.98 | 累积占据概率的下限和上限 |
| `p_occ` | 0.80 | 判定体素被占据的概率门槛 |
| `max_ray_length` | 5.0 | 射线处理的最大长度；更远输入会按逻辑截断，不能等同于雷达物理量程 |
| `vis_height` | 1.0 | 发布地图可视化时相对传感器高度的上方显示截断，不是碰撞检测车高 |
| `show_occ_time` | false | 耗时诊断开关；当前打印分支已被注释，仅修改此值不会输出原有耗时日志 |

概率应在 0～1 内，通常保持 `p_hit > 0.5`、`p_miss < 0.5` 和 `p_min < p_occ < p_max`。命中积累太慢会影响障碍确认，清除太慢会残留旧障碍。

### 3.5 轨迹管理 manager

| 参数（前缀 `manager.`） | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `max_vel` | 0.75 | 轨迹生成、时间分配和可行性检查使用的最大速度 |
| `max_acc` | 0.5 | 轨迹可行性检查使用的最大加速度 |
| `max_jerk` | 4.0 | jerk（加速度变化率，m/s³）配置；当前仅加载存储，未发现后续作为硬约束使用，不能依赖其限制实际 jerk |
| `control_points_distance` | 0.2 | B-spline 控制点间距尺度，影响初始化密度和时间间隔；更小增加优化开销 |
| `feasibility_tolerance` | 0.5 | 速度/加速度可行性检查的相对容差，门槛约为限制值 × (1 + 容差)；0.5 对应约 50% 放宽，不是额外避障距离 |
| `planning_horizon` | 7.5 | 管理器内部初始化等逻辑使用的规划范围；建议与 `fsm.planning_horizon` 协调 |
| `max_warm_start_deviation` | 0.5 | 实测位置偏离旧轨迹复用参考点超过此距离时放弃 warm start，重新初始化 |

### 3.6 B-spline 优化 optimization

| 参数（前缀 `optimization.`） | 配置值 | 意义与功能 |
| --- | ---: | --- |
| `lambda_smooth` | 1.0 | 平滑代价权重，偏好控制点变化平顺 |
| `lambda_collision` | 1.0 | 障碍碰撞/间距代价权重 |
| `lambda_feasibility` | 0.1 | 速度和加速度超限代价权重 |
| `lambda_fitness` | 1.0 | 轨迹细化中贴合参考路径的代价权重 |
| `dist0` | 0.2 | 优化器碰撞代价的期望间距尺度；与地图膨胀共同作用，不是独立的紧急停车距离 |
| `max_vel` | 0.75 | 优化器速度限制参考值，建议与管理器和控制器能力协调 |
| `max_acc` | 0.5 | 优化器加速度限制参考值 |
| `order` | 3 | B-spline 次数，当前为三次；控制点约束和后续轨迹处理与此耦合，不建议作为普通调速参数更改 |

各权重作用于不同量纲、不同尺度的代价，数值相同不代表影响相同。优化中的软惩罚不等同于硬件运动限制或绝对碰撞保证。

## 4. 关键点序列：keypoints.example.yaml

```yaml
scan_planner_node:
  ros__parameters:
    fsm.navi_mode: 2
    fsm.waypoints: [0.0, 0.0, 0.3, 2.0, 0.0, 0.3]
```

| 参数 | 意义与功能 |
| --- | --- |
| `fsm.navi_mode` | 设为 2 才使用预设关键点模式 |
| `fsm.waypoints` | 按 `[x0,y0,z0, x1,y1,z1, ...]` 展平的浮点数组，单位 m；示例包含两个点，按顺序导航 |

数组必须非空，长度必须为 3 的整数倍，否则启动会抛出异常。关键点坐标应与规划器使用的里程计/地图参考系一致，Z 是规划参考高度，不自动做 TF 转换或贴地。当前预设序列逻辑依次规划到各点，障碍变化仍由局部重规划处理；关键点本身不应放在障碍体内。

使用支持 `keypoints_file` 的入口：

```bash
ros2 launch scan_planner run.launch.py \
  navi_mode:=2 keypoints_file:=/absolute/path/to/keypoints.yaml
```

必须显式给出 `navi_mode:=2`，因为该入口最后加载的启动参数会覆盖文件里的模式值。该入口默认外部 `/LIO/*` 接口，接入本工作区 `/odom`、`/registered_scan` 时还需核对/调整启动文件中的输入映射与点云坐标约定。

也可通过 `ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml` 生成文件，详见项目 `tools/README.md`。只修改本示例文件不会自动加载到其他启动入口。

## 5. 小车 LIO 覆盖：car_lio.yaml

该文件由 `scan_planner_car_lio_launch.py` 加载，覆盖基础值：

| 节点 | 参数 | 覆盖值 | 用途 |
| --- | --- | --- | --- |
| `scan_planner_node` | `fsm.navi_mode` | 1 | 接收目标点，默认目标话题由 launch 映射为 `/tare_scan/goal` |
| `scan_planner_node` | `fsm.use_controller_progress` | true | 使用小车控制器反馈的实际轨迹执行进度 |
| `scan_planner_node` | `grid_map.sensor_type` | lidar | 使用雷达点云输入 |
| `scan_planner_node` | `grid_map.cloud_is_world` | true | `/registered_scan` 已配准到参考系，不再按局部雷达点处理 |
| `scan_planner_node` | `grid_map.need_extrinsic` | false | 此接入约定下不再进行额外外参处理 |
| `scan_planner_node` | `grid_map.frame_id` | odom | 地图参考系与外部数据统一 |
| `scan_planner_node` | `grid_map.double_cylinder_radius` | 0.3 | 适配含车轮约 0.46 m 宽的小车包络 |
| `scan_planner_node` | `grid_map.double_cylinder_offset` | 0.13 | 调整前后圆柱中心偏移 |
| `scan_planner_node` | `manager.max_vel` | 0.3 | 降低轨迹生成速度 |
| `scan_planner_node` | `optimization.max_vel` | 0.3 | 同步降低优化器速度参考 |
| `closed_loop_controller_car` | `odom_frame` | odom | 校验里程计参考系 |
| `closed_loop_controller_car` | `max_vx` | 0.3 | 同步降低实际控制速度上限 |

## 6. 调参时的关联检查

1. 先统一时钟、坐标系、点云是否已配准的约定；坐标或时钟错误不能靠调增益解决。
2. 按实际碰撞几何设定双圆柱半径和偏移，再检查体素分辨率、Z 膨胀和 `optimization.dist0` 的共同影响。
3. 协调 `manager.max_vel/max_acc`、`optimization.max_vel/max_acc` 与控制器限速/加减速，避免规划轨迹长期超出车辆能力。
4. 小车优先调前视距离、原地转向滞回和限速，再调整增益。追踪丢失应先核查路径、定位与执行进度，不直接放大误差门槛。
5. 关键点模式先用少量可达点验证顺序和高度，确认终点到达后再增加序列长度。

以上参数属于 SCAN-Planner，不使用 FAR 的 `robot_radius`、`safe_margin`、`stop_dist`、`slow_dist` 那套局部控制逻辑。
