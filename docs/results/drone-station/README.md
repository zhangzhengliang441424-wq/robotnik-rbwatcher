# 同一架 X500，两次独立派飞

一座 [Robotnik 变电站](https://github.com/RobotnikAutomation/robotnik_gazebo_worlds/tree/92dba6aa0a25fe24eded378c01c945e0c558f533/electrical_substation_world)、两台待命的 RB-Watcher 和一个 PX4 实例。第一趟由 Python 程序选择 N08，第二趟通过终端选择 N01。两次都由飞控自行完成仿真起飞、悬停取图、返航、降落和上锁。两次之间未重启场景或飞控。全程没有加载任务分配器。

![两条实测路线、仿真高度和相机取图时间](track.svg)

| 第 1 趟　N08 | 第 2 趟　N01 |
|---|---|
| [![N08 下视相机中的站内构架和道路](flight/e043f95e36bc41c7a696396083b665d5/frame.png)](flight/e043f95e36bc41c7a696396083b665d5/frame.png) | [![N01 下视相机中的两台车与站内设备](flight/4383469a95f04d30934941def773b96d/frame.png)](flight/4383469a95f04d30934941def773b96d/frame.png) |
| [飞行回执](flight/e043f95e36bc41c7a696396083b665d5/observation.json)　取图 19.596 s，往返 43.596 s | [飞行回执](flight/4383469a95f04d30934941def773b96d/observation.json)　取图 19.000 s，往返 44.000 s |
| PX4 估计位置距目标 0.043 m，Gazebo 真值距目标 0.085 m | PX4 估计位置距目标 0.092 m，Gazebo 真值距目标 0.258 m |

时间以各自接受任务后的仿真起点为零。取图使用图像时间戳。两种偏差均为取图确认时所记录位置与[目标点](flight-plan.json)的三维欧氏距离。它们不能直接作为实机定位精度。原图均由 Gazebo 渲染，点击可以打开 640 × 480 原图。本例只验证飞行和有效采样，未判断设备是否有缺陷。

## 先验证已有结果

只需要 Python 环境。在仓库根目录运行这两条命令，不会启动场景或连接设备。

```bash
bash robotnik.sh drone setup --host
bash robotnik.sh drone check docs/results/drone-station --expect N08 N01
```

在[事件表](events.jsonl)找到两条 `submitted` 和对应的两条 `finished`。每个任务的 `token` 是照片所在的目录名。[核验结果](audit.json)列出两份回执及其 SHA-256。命令会重新验证飞行计划、取图窗口、位置、落地状态、任务顺序、照片和回执，摘要用于比对。校验通过说明这组文件相互匹配。

## 再自己飞一轮

先按[无人机指南](../../DRONE.md)准备环境。在终端 A 启动同场仿真。

```bash
bash robotnik.sh drone start --name station-demo
```

终端 B 每次只执行一步。第一趟上锁后，第二次 `ready` 会等待飞控重新完成检查。

```bash
bash robotnik.sh drone ready
python3 -m practice.drone.examples.inspect_station N08
bash robotnik.sh drone ready
bash robotnik.sh drone fly N01
bash robotnik.sh drone stop
```

回到两个终端都空闲的状态后导出这次的记录。新的文件名、图像和时间会随运行改变。

```bash
bash robotnik.sh drone archive practice/results/station-demo --out practice/results/station-proof --track
```

## 怎样拿这些数据做实验

- [位置数据](track.csv)共 502 个样本。每趟都从准备飞行记录到上锁，保留阶段切换，其余采样通常相隔至少 0.1 仿真秒。位置保留到小数点后五位。`x_m, y_m, z_m` 来自 PX4，经转换进入 `robot_map`。`truth_*` 来自 Gazebo，适合离线评估。CSV 和 SVG 只是[遥测的派生结果](../../../practice/drone/track.py)，不参与飞控。
- [起飞前](ros-ground.json)和[飞行中](ros-airborne.json)各单独运行一次 [ROS 2 订阅检查](../../../practice/drone/tests/ros_probe.py)。两次均收到两车里程计、X500 下视图像与真值位姿，四个话题各至少三个递增时间戳。第二次记录到的高度为 10.826 m。这两份快照由独立检查产生，普通归档不自动添加。
- [会话版本](session.json)记录启动时的 Git 基点、模块摘要与实际镜像 ID。运行时基点为 `f0cc5dc`，包含随后提交的控制台和示例程序改动，运行中修正了终端显示次序。飞行控制逻辑未在两趟间修改。完整的版本信息以本次各文件的摘要为准。[仿真器清单](flight/simulator.json)固定 PX4 及模型版本。场景来自 [Robotnik 工作坊](https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop/tree/9ef92fb7e652293c9c66a713c4d937700023ea96)，[场景与模型来源](../../SHARED_GOALS.md)另列说明。
