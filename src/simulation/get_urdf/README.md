# get_urdf

**仿真环境启动包**，包含机器人 URDF、Gazebo 世界和 RViz 配置。

## 核心文件

| 文件 | 用途 |
|------|------|
| `launch/get_urdf_launch.py` | 启动 Gazebo + 生成机器人 + RViz |
| `launch/gazebo_worlds_launch.py` | 适配外部 gazebo_worlds 数据集及模型搜索路径 |
| `model/simple_car.urdf` | 四轮滑移转向机器人 URDF |
| `worlds/test_world.world` | Gazebo 仿真世界 |
| `rviz/nav2_new.rviz` | 仿真模式 RViz 配置 |

## 启动流程

1. 启动 Gazebo + 加载 world
2. 发布 `/robot_description`
3. 延迟 3s 后生成 `simple_car`
4. 启动 RViz

## 换地图

修改 `get_urdf_launch.py`: `world_file_path` → 新 world 文件。详见 `docs/changemap.md`。

## 外部 gazebo_worlds 数据集

`gazebo_worlds_launch.py` 用于 Gazebo Classic 11 / ROS 2 Humble，复用
`get_urdf_launch.py` 加载小车、雷达、robot_state_publisher 和 Gazebo ROS 插件。

### 启动

Windows 的 `D:\dataset\SLAM\gazebo_worlds` 在 WSL 中对应
`/mnt/d/dataset/SLAM/gazebo_worlds`，目录中应有 `models/` 和 `worlds/`。
模型、网格、纹理直接从这个目录读取，无需复制整个数据集。

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
source /opt/ros/humble/setup.bash
colcon build --packages-select get_urdf
source install/setup.bash

# ================ Gazebo 世界 + 小车 + 单线雷达 ================
ros2 launch get_urdf gazebo_worlds_launch.py world:=house
```

选择另一个世界：

```bash
ros2 launch get_urdf gazebo_worlds_launch.py world:=warehouse
ros2 launch get_urdf gazebo_worlds_launch.py world:=office_small
ros2 launch get_urdf gazebo_worlds_launch.py world:=simple_env_1
```

`world` 可以带 `.world` 后缀，也可以给绝对路径。
列出该目录中的世界（不启动仿真）：

```bash
ros2 launch get_urdf gazebo_worlds_launch.py list_worlds:=true
```

### 参数

- `dataset_dir`：数据集根目录，默认 `/mnt/d/dataset/SLAM/gazebo_worlds`。
- `world`：默认 `house`。
- `robot`：默认 `diff_robot_2d_laser_odom`，也可选 `simple_car` 或 `diff_robot_2d`。
- `spawn_x` / `spawn_y` / `spawn_z` / `spawn_yaw`：默认 `0 / 0 / 0.10 / 0`。
  不同世界的可行驶区域、地板高度不同；高架地板和地形需手动设置出生位置。
- `gui`：默认 `true`；`gui:=false` 仅启动 gzserver。
- `rviz`：默认 `false`；完整建图链路的 RViz 由 bringup 包启动。
- `extra_model_path`：额外模型根目录，多个 Linux 路径用冒号分隔。
- `lidar_horizontal_samples` / `lidar_vertical_samples`：默认 `0`，沿用所选 URDF。

例如调整出生点和小车模型：

```bash
ros2 launch get_urdf gazebo_worlds_launch.py \
  world:=warehouse robot:=diff_robot_2d_laser_odom \
  spawn_x:=0.0 spawn_y:=0.0 spawn_z:=0.15 spawn_yaw:=1.57
```

### 模型依赖与算法链路

launch 自动配置 `GAZEBO_MODEL_PATH` 与 `GAZEBO_RESOURCE_PATH`，同时保留
Gazebo 系统材质路径。它优先加载数据集模型，并补充本机已有的标准模型库
`~/.gazebo/models/gazebo_models`、`~/.gazebo/models`、系统模型和包内 deps。
若 world 直接引用的模型缺失，会在启动前列出模型名，可用 `extra_model_path`
补充其父目录。当前数据集的 `office_env_large.world` 缺少 `bowl_1`。

`warehouse.world` 中有两处重复实体名；launch 自动在
`~/.ros/gazebo_worlds/` 生成重命名后的运行副本，避免 Gazebo 拒绝加载重复模型。
源 world、模型和纹理保持原样。

默认小车发布 `/scan_raw`、`/odom_sim`、`/imu`，接收 `/cmd_vel`。
这个 launch 负责仿真，不启动 RF2O、slam_toolbox、Nav2 或 HGVD；
RF2O 仍负责发布 `odom -> base_footprint`，避免 Gazebo 重复发布里程计 TF。
接入现有建图链路时，把脚本中的 Gazebo 窗口改为调用本 launch，其余算法窗口沿用。
停止运行的完整链路仍使用 `bash scripts/helper/kill_all.sh`。
