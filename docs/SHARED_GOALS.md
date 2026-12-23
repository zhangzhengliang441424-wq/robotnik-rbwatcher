# 选同一台设备，让车和无人机各去自己的观察点

在 [paired.yaml](../practice/experiments/paired.yaml) 中，地面任务是拍照 G08 和扫描 L01。选中一项后，平台把它设为高优先级，增加同一设备的一项航拍任务。另一项地面任务保留。启动后由分配器决定给谁，车和飞机可以在仿真中同时工作。

| 选择的地面任务 | 地面目标，米 | 允许的空中观察点 | 增加的任务 |
|---|---|---|---|
| G08 拍照（默认） | (−3.2, −3.342) | N08，平面位置 (−4.71, −3.0) | AIR_G08 |
| L01 激光扫描 | (0, −4) | N01，平面位置 (1.0, −1.0) | AIR_L01 |

两个任务都检查 `station_electrical_stuff_part_1`，观察方向与传感器不同。车只能走可通行的地面，飞机只能去计划中的具名点。鼠标选择的是表中的一行，点击坐标不会转成飞控设定点。此功能仅限仿真。**先航拍、等证据、再派车** 的流程见 [review 教程](ALGORITHM_GUIDE.md)，适合有前后依赖的任务。

## 一、先看任务怎样变化

先做一次[准备](EXPERIMENT_GUIDE.md#0-准备一次)。下面各步分别回答三个问题。

1. 这个场景有哪些可选设备和观察点？

```bash
bash robotnik.sh lab inspect paired
```

2. 如果选扫描点 L01，第一轮谁能接到什么任务？

```bash
bash robotnik.sh lab plan paired --target L01 --mode oath
```

在默认种子 42 上，你会看到下面这份分工。先试着回答，为什么二号车能拍照，最后一号车接到了 G08？

| 任务 | 一号车 | 二号车 | 无人机 | 首轮交给谁 |
|---|---:|---:|---:|---|
| G08 拍照 | 9.53 秒 | 14.19 秒 | — | 一号车 |
| L01 扫描 | — | 8.16 秒 | — | 二号车 |
| AIR_L01 到 N01 观测 | — | — | 17.45 秒 | 无人机 |

横线表示不能接这项任务。一号车没有扫描能力，二号车是唯一能做 L01 的车。这一轮把高优先级的 L01 交给二号车，一号车同时去 G08。航拍时间包含往返，地面时间估算到达首个任务点。它们是离线模型的预估值。

3. 每个任务什么时候被提交、执行、完成？

```bash
bash robotnik.sh lab run paired --target L01 --step --out practice/results/paired-01
```

按回车逐步推进。默认离线步长是 0.5 秒，所以预估的 8.16 秒要到第 8.5 秒才会确认完成。接着是第 10 秒的 G08，最后是第 17.5 秒的 AIR_L01。按 `c` 可以一次跑完。最后核对任务编号。

```bash
bash robotnik.sh lab check practice/results/paired-01 --expect G08 L01 AIR_L01
```

这个小例子便于核对接口。直线最近邻、路网最近邻和 OATH 在种子 42、43 上共跑了 6 轮，18 项全部完成，离线完工时间均为 17.5 秒。要看算法差异，建议再试 [air-ground 动态实验](PLATFORM_RESULTS.md)。

```bash
bash robotnik.sh lab batch paired --target L01 --seeds 42 43 --dry-run
```

去掉 `--dry-run` 就能批跑。还可用批次 YAML 的 `target` 字段固定目标。同一批里每个场景都要包含该目标。比较不同分配器时保持选点一致。

## 二、在 RViz 里点选

![RViz 的 Publish Point 工具和协同选择。绿圈选中 L01，对应 N01，仍在等待开始](results/paired-rviz.png)

看图先找两处。右下角的绿圈表示已经选中 **L01 扫描和 N01 航拍**。顶部的 `PAUSED` 表示尚未派单，仍可换目标。地图上的两辆车在等开始。

![同一轮实验第 29 秒。两辆车都已完成，无人机正在降落](results/paired-running.png)

这一轮开始后，顶部显示 `RUNNING`。第 29 秒，地面两项均已交回结果，无人机正在降落。即使已经拍到图像，进度仍是 **2/3**。飞控返回完整执行回执后才会变成 **3/3**。

两张图取自同一轮 Gazebo、Nav2 和 PX4 同场仿真。测试程序向 RViz 的 **Publish Point** 工具使用的 `/oath/target` 话题发了两条 `PointStamped`，没有操作实体鼠标。启动前选中 L01，启动后尝试改选 G08，已派出的任务没有改变。第二张由单独的只读 RViz 窗口显示同一轮实时状态。[看任务顺序和回执](results/paired-selection/) 或在本地打开[可拖动的轨迹回放](results/paired-replay.html)。

以下操作在有图形桌面的工作站上进行，先完成 [Gazebo 和 PX4 准备](PX4.md#1-先在同一座变电站复现)。各终端都在项目根目录。

1. **终端 A** 启动一套空地仿真，关掉默认的课堂 RViz，稍后打开巡检地图。

```bash
bash robotnik.sh start fleet px4:=true truth_map_tf:=true rviz:=false
```

2. **终端 A** 接入调度器，保持它运行。等待 `OATH lease acquired`。

```bash
bash robotnik.sh oath-gz --scenario paired --mode oath
```

3. **终端 B** 打开巡检地图。点击工具栏的 **Publish Point**，再点蓝色方块 L01 附近。绿圈表示选中，顶部显示 `PAUSED` 和 `L01 + N01`。同一时刻只能选一个目标。点位必须位于 `robot_map`，且在 0.75 米内只有一个候选。未命中时保持上次选择。

```bash
bash robotnik.sh oath-map
```

4. **终端 C** 也能用编号选择，适用于没有桌面的机器。无桌面时第一步同时加 `gui:=false` 并跳过第三步。只需用一种方式选择。

```bash
bash robotnik.sh oathctl select_target '{"task":"L01"}'
bash robotnik.sh oathctl status
```

5. 确认状态中 `shared_goal` 是目标组合，三台设备均已就绪。在 **终端 C** 明确开始。首次开始或恢复后目标锁定，暂停也不能修改。每次选择记为 `target_selected`，实际采用的组合记为 `shared_goal`。两者可在 `events.jsonl` 中查阅。

```bash
bash robotnik.sh oathctl start
```

6. 完成后按 [暂停与释放步骤](PX4.md#自己控制实验的开始与结束) 退出。重复做实验时也可以直接指定 `bash robotnik.sh lab run paired --backend gazebo --target L01`，平台会独立冷启动，在任务结束后关闭本轮仿真。

## 三、给另一个设备加观察点

复制场景 YAML，地面 CSV 中为任务写入设备标识。在两份仿真飞行计划中为同一设备配置观察点。确认地图、坐标、半径、高度、禁入区和仿真路径后，在场景文件中把地面任务编号映射到观察点编号。

```yaml
shared_goal:
  default: G08
  views: {G08: N08, L01: N01}
```

`AIR_地面任务编号` 是平台保留的航拍任务名。若点位不存在、设备不一致或编号重复，平台会拒绝该配置。该映射不表示净空、图像覆盖或航线避障已经验证。先做 `inspect` 和 `plan`，再仿真。

## 上游核查和复用依据

2026-12-19 至 20 日核对了公开仓库、工作坊子模块和本地可见远端分支。不包含未公开仓库或未发布的硬件集成。

- [RobotnikAutomation 工作坊](https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop/tree/9ef92fb7e652293c9c66a713c4d937700023ea96) 使用 [electrical_substation_world](https://github.com/RobotnikAutomation/robotnik_gazebo_worlds/tree/92dba6aa0a25fe24eded378c01c945e0c558f533/electrical_substation_world)。原项目已通过子模块取得这个世界，沿用它的完整场景、RB-Watcher 和已有地图对齐。核对了场景库 8 个、仿真库 15 个、描述库 36 个可见远端分支的文件名，未定位到可直接启用的电站 PX4 多旋翼包。官方其他仓库里的 [PX4 入口示例](https://github.com/RobotnikAutomation/robot_localization_utils/blob/e9c2ad4516f7ebf1782f6852f3baa3c6e30bd5c4/launch/px4.launch) 是 ROS 1 MAVROS 连接配置。
- 另一个作者的 [swarmbots](https://github.com/leonarpro68-cmd/swarmbots/tree/8a03f8d4ca424b7672ef438e59c97db289b59dba) 有裁剪过的电站和可选 X3。[启动器](https://github.com/leonarpro68-cmd/swarmbots/blob/8a03f8d4ca424b7672ef438e59c97db289b59dba/swarm_ws/src/swarm_worlds/launch/sim_summit.launch.py) 默认 `n_drones=0`，使用 Gazebo 的 `MulticopterVelocityControl` 和速度命令。[目标控制器](https://github.com/leonarpro68-cmd/swarmbots/blob/8a03f8d4ca424b7672ef438e59c97db289b59dba/swarm_ws/src/swarm_behavior/swarm_behavior/drone_go_to_goal.py) 与地面车共用 RViz 目标。这里借鉴了共享选点的交互，在 [SharedGoal](../practice/oath/shared_goal.py) 中独立实现，保留 PX4 X500、MAVLink、下视相机和现有的任务证据。
- 上述第三方仓库的 [swarm_worlds 包](https://github.com/leonarpro68-cmd/swarmbots/blob/8a03f8d4ca424b7672ef438e59c97db289b59dba/swarm_ws/src/swarm_worlds/package.xml) 标为 Apache-2.0，[X3 模型元数据](https://github.com/leonarpro68-cmd/swarmbots/blob/8a03f8d4ca424b7672ef438e59c97db289b59dba/swarm_ws/src/swarm_worlds/models/x3_uav/model.config) 另列了 Open Robotics 作者。未复制其网格、纹理、控制器或裁剪后的电站。若研究问题改成比较飞行器动力学，需要单独核查模型许可、旋翼参数、坐标系、传感器和 PX4 机型配置。
