# HGVD 探索目标到达与任务收尾

## 行为

HGVD 的探索目标原来必须等 NavigateToPose 完整结束，包括终点朝向；停在点旁边时可能一直保持旧任务。RViz 手动目标会抢占旧任务，形成“必须再点一次才继续”的现象。

现在探索点进入 0.10 m 范围并持续 1 s，就取消末端对齐，收到 CANCELED 结果后记为探索到达，再在下一规划周期选择目标。原生 Nav2 SUCCEEDED 同样正常收尾；不将 ABORTED 伪装为成功。

到目标的距离连续 20 s 没有累计改善至少 0.05 m，则取消旧目标；收到终态后将该点冷却 30 s，重新选择。不是把机器人任何位移都当进展，因此原地摆动不能无限延长任务。绕障时暂时远离目标也可能触发这个探索策略，届时会切换其他候选。

默认 `allow_goal_switching: false`，仍有效的目标不再因为候选评分变动被途中打断；失效、超时和无进展仍会触发取消。可显式设置为 true 恢复以前的评分主动换点策略。

取消期间不派发新导航或恢复动作，避免新旧任务抢占。仍保留 120 s 总超时。Nav2 继续负责路径与运动碰撞检查、RPP 跟踪及 velocity_smoother。

只改变 HGVD 普通探索点；返航目标与手动 Nav2 Goal 仍使用 Nav2 的 5 cm / 约 10° 到达判定。机器人处于障碍、未知空间或没有合适候选时，仍可能等待，不能强制派发不安全目标。

## 参数与文件

参数在 `src/planning/exploration/hgvd-exploration/config/hgvd_lio_sim.yaml`：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| exploration_arrival_distance_m | 0.10 | 探索点到达半径 |
| exploration_arrival_hold_s | 1.0 | 连续满足半径的时间 |
| exploration_progress_timeout_s | 20.0 | 无距离改善等待时间 |
| exploration_progress_distance_m | 0.05 | 累计距离改善门槛 |
| failed_goal_retry_s | 30.0 | 失败点冷却 |

实现：`src/planning/exploration/hgvd-exploration/src/explorer.cpp`。
回归测试：`test/explorer_arrival_test.py`，模拟三个连续到达、延迟取消结果、无进展取消和自动派发第五个目标，并断言没有提前派发或立即复用失败点。

## 运行

```bash
cd /home/ros/rosws/LIO_Nav2_ROS2
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
```

默认启动 Gazebo / RF2O / ScanTF / slam_toolbox / Nav2 / velocity_smoother / HGVD / RViz，无需设置 Nav2 Goal Pose。

查看：`tmux attach -t mapping_rf2o`，切到 HGVD 窗口。日志出现 `HGVD goal finalized: reached` 后应继续出现 `Navigating to HGVD viewpoint`；无进展则出现 `no distance progress` 和 `finalized: no progress`。

停止：`bash scripts/helper/kill_all.sh -f`。

额外将 get_urdf 的生成服务等待超时从 30 s 延长为 120 s，避免外部大世界加载较慢时生成小车失败。

实测证据保存于忽略目录 `log/hgvd_goal_handoff/`。

## 最终完整链路实测

office_cpr 世界，Gazebo 从 (0,0,0.10) 启动。全程未发送手动 Nav2 Goal。四个探索点分别在 0.057 m、0.060 m、0.068 m、0.062 m 距离处自动收尾，并各在约 0.5 s 后自动派发下一目标。中途仍有地图更新导致的目标失效取消，随后能够自动继续，不将这些取消记为到达。

15 项测试通过（0 errors / 0 failures），使用与运行脚本相同的 rmw_cyclonedds_cpp。未指定 RMW 的一次测试环境未发现地图，已以正确 RMW 重新执行并全部通过。

## 无探索点自动返回 home

标准参数、2dslam/mapping_rf2o_2dlidar_sim.sh 及 2D 探索组合 launch 默认启用 return_to_start。home 为当前进程启动后、地图和 TF 有效且规划起点无需借用附近空闲格时，记录的第一个机器人 map 位姿（包含朝向），不是硬编码的地图 (0,0)。启动日志会输出 Recorded home pose。

无活跃目标且没有符合过滤条件的可达探索点时，切换为返航并由 Nav2 导航到 home。即使候选点只是被临时排除，也会按此策略立即返航。返航成功后停止探索；失败冷却后重试，最多三次。地图/TF 尚未就绪或 home 不可达时等待，保留碰撞检查。

```bash
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr
# 本次不返航时可显式关闭：
bash scripts/2dslam/mapping_rf2o_2dlidar_sim.sh world:=office_cpr return_to_start:=false
```

新增 explorer_return_home_test 模拟探索后候选耗尽，验证目标为原始 home、首次返航失败后仍返回相同 home，以及成功后不再派发目标。
