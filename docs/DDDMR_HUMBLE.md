# DDDMR 四包结构（ROS 2 Humble）

现在仅有四个 ROS 包；local 内部的子目录是普通 C++ 模块，没有独立的 package.xml。

| 包 | 内容 | 工作区内依赖 |
|---|---|---|
| dddmr_global_planner | C++ 全局规划、三维感知、GetPlan Action | 无 |
| dddmr_local_planner | 局部规划、轨迹数据与生成器、评分器、恢复行为、公共状态枚举 | dddmr_global_planner |
| dddmr_explorer | 地面边缘探索、GetKeyFrameCloud Service | dddmr_local_planner |
| dddmr_global_python | Python 三维全局规划与 ROS 2 接口 | 无 |

三维感知源码位于 global 包的 perception/，供 global 和 local 共用；不再保留独立的
perception_3d 或 dddmr_sys_core ROS 包。局部包内部仍按 base_trajectory、trajectory_generators、
mpc_critics、local_planner、recovery_behaviors 划分源码，便于维护，统一由根 CMakeLists.txt 编译。
插件的 C++ 类名和算法保持不变，插件索引已归属新的包名。

## 编译与环境

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/build/build_dddmr_humble.bash
source /opt/ros/humble/setup.bash
source install_dddmr/setup.bash
```

使用独立的 build_dddmr 和 install_dddmr，不会将旧的十包安装结果混入新环境。
small_gicp 所需的少量头文件已内置于 global 包的 third_party/small_gicp，并保留 MIT 许可；
不再依赖任何旧 install。其他 ROS 依赖均在 package.xml 声明。

本次 WSL 验证跨进程 TF 时使用已安装的 Cyclone DDS：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

相关节点应使用相同的 RMW 实现。没有修改系统全局配置。

## 常用入口

```bash
ros2 launch dddmr_global_python planner.launch.py
ros2 launch dddmr_explorer explorer.launch.xml
ros2 run dddmr_global_planner global_planner_node
ros2 run dddmr_local_planner local_planner_node
ros2 run dddmr_local_planner recovery_behaviors_node
```

C++ 节点需要通过 --ros-args --params-file 指定匹配的参数文件，并有对应 TF、地图和传感器输入。
原有 global/local 演示 launch 文件仍使用外部 mcl_3dl 地图发布器；原有一体化探索演示
还依赖 lego_loam_bor 和 p2p_move_base。这些外部包不属于此次四包整合。

## 接口迁移（外部节点需要同步）

| 原类型 | 新类型 |
|---|---|
| dddmr_sys_core/action/GetPlan | dddmr_global_planner/action/GetPlan |
| dddmr_sys_core/action/PToPMoveBase | dddmr_local_planner/action/PToPMoveBase |
| dddmr_sys_core/action/RecoveryBehaviors | dddmr_local_planner/action/RecoveryBehaviors |
| dddmr_sys_core/action/TagDocking | dddmr_local_planner/action/TagDocking |
| dddmr_sys_core/srv/GetKeyFrameCloud | dddmr_explorer/srv/GetKeyFrameCloud |

接口字段与话题、Action、Service 名称保持不变，但 ROS 类型的包名已经改变。
旧的外部 p2p_move_base、SLAM 节点必须修改 include/import、类型引用和包依赖后重新编译；
不会通过额外的兼容包保留旧类型。Python ROS 模块改为 dddmr_global_python，纯算法模块
仍为 dddmr_py。C++ 状态枚举改为 dddmr_local_planner 命名空间。

## 备份与源代码来源

整合前的源代码压缩备份位于 .cache/dddmr_before_four_packages_*.tar.gz；旧 build/install
位于 .cache/dddmr_legacy_build_*/。它们不参加 colcon 源码发现，且已加入 Git 忽略规则。
依赖源码来源：dfl-rlab/dddmr_navigation，提交 d33550f211409199b2fe1c2da3a00acc15ed55da。
保留原 BSD 许可；Python 包保留原许可声明。本次只调整组织、构建和接口归属，不增加爬坡或探索能力。

## 本次验证结果

- 构建结果：`4 packages finished`，没有失败包。
- 源码发现和最终 ament 安装索引均仅包含上述四个 DDDMR 包；内部模块没有独立 package.xml。
- 15 个 ROS 2 XML 启动文件解析成功，旧包名引用已更新。
- 原有 Python 测试 23 项通过；话题测试生成 44 个路径点，并正确清空不可达目标的路径。
- 五个迁移接口的定义与备份逐字一致，并通过新类型的序列化/反序列化往返测试。
- 全局感知插件索引 1 份、局部插件索引 3 份均能从新包名下找到。
- 全局节点、局部节点、恢复行为节点启动检查通过；explorer.launch.xml 正常启动并退出。
- 四个主要可执行文件的动态库检查通过。测试使用隔离的 ROS Domain 和 Cyclone DDS，没有向车辆发送目标或控制指令。

验证范围为构建、接口、插件加载和启动，不包含实车闭环导航或多楼层探索覆盖。
