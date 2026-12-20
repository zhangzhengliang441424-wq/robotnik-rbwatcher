# 变电站空地协同巡检实验平台

在同一座变电站里，给两辆 RB-Watcher 和一架 PX4 多旋翼分配拍照、激光扫描与空中复核任务。仓库保留 OATH 论文复现，也提供替换分配算法、编写任务程序和批量比较的接口。

**第一次看项目，先打开 [空地接力仿真记录](docs/results/gazebo-review/README.md)**。从一号车拍照开始，跟着时间线看到无人机复核、返航和二号车补扫。照片和点云都在仓库内。无需先装 ROS。再看 [11 项动态巡检回放](docs/results/gazebo-dynamic/)，观察二号车下线时的任务中断和重派。

**想看车和无人机怎么配合，可以下载 [11 项任务的交互回放](docs/results/dynamic-replay.html)**。在 GitHub 文件页选择“下载原始文件”，再用浏览器打开。点 2.00 秒看二号车中断 P06，点 19.20 秒看 X500 第一次取图，点 57.60 秒看 P06 重新派发。回放只读本地记录。

[![同场仿真第 19.20 秒的设备位置、飞行高度和前后事件](docs/results/dynamic-replay.png)](docs/results/dynamic-replay.html)

| 想做什么 | 从这里开始 |
|---|---|
| 理清一次实验的顺序，自己改一项条件 | [新手实验指南](docs/EXPERIMENT_GUIDE.md) |
| 保留原来的三个对照组，再加自己的算法 | [接口和独立算法示例](docs/ALGORITHM_GUIDE.md) |
| 在 RViz 点选同一台设备，让车和飞机配合 | [共享选点、原项目核查和操作截图](docs/SHARED_GOALS.md) |
| 在同一个 Gazebo 世界里看车和飞机工作 | [PX4 与变电站仿真](docs/PX4.md) |
| 看算法怎样读取真实渲染的航拍图并触发地面补检 | [同场实验、照片与可核验回执](docs/results/gazebo-program/) |
| 跟着做一组对照实验，弄清二号车掉线为什么有时反而更快 | [20 个种子的配对结果和任务顺序](docs/results/outage/) |
| 查某一次实验的照片、曲线或失败记录 | [全部 7 份归档与批量对照索引](docs/results/) |
| 看论文复现、控制变量和验证边界 | [复核结果](docs/PLATFORM_RESULTS.md) · [原 OATH 说明](practice/oath/README.md) |
| 理解代码如何分层、下一步怎么扩展 | [架构与改进建议](docs/PLATFORM_ARCHITECTURE.md) |

## 从第一轮分配学起

建议用 Ubuntu 24.04、Python 3.12，在仓库根目录打开终端。首次需要能访问 GitHub 与 PyPI，并安装 Git 和 `python3-venv`。离线巡检无需 Gurobi。原论文取送货模型另有依赖。

```bash
bash robotnik.sh oath-setup
bash robotnik.sh lab list
```

先看有哪些设备、初始任务和定时事件。

```bash
bash robotnik.sh lab inspect air-ground
```

只算第一轮，看看谁能做什么、每项大概要多久。此时不会派车或起飞。

```bash
bash robotnik.sh lab plan air-ground --mode oath
```

再用离线运动模型逐步执行。按回车看下一次变化，输入 `c` 连续跑，输入 `q` 停止。终端会打印本次独立结果目录。

```bash
bash robotnik.sh lab run air-ground --mode oath --step
```

## 熟悉后再批跑

原有三个模式仍可单独运行。以下命令按两个场景、三种算法、两个随机种子运行 12 轮。加上 `--dry-run` 可先看组合。常用组合也可以写进 [批次配置](practice/experiments/batches/three.yaml)。每轮保存输入和结果，最后打开输出目录中的 `report.html`，点击算法名查看派单时间线。

```bash
bash robotnik.sh lab batch ground air-ground --seeds 42 43
```

![空地动态巡检样例，包含三个原始对照、稀缺能力保护和独立匹配算法](docs/results/air-ground.png)

图中额外两种算法的命令、旧版 Gazebo 批跑和如何阅读这张表，见 [实验指南](docs/EXPERIMENT_GUIDE.md)。

## 换论文时，哪些需要动

1. [场景配置](practice/experiments/scenes/) 定义地图、车队与飞行计划。
2. [实验 YAML](practice/experiments/) 选择开局 CSV 和定时事件。
3. [任务程序](practice/oath/programs/) 的 `decide(snapshot)` 决定何时补检、改优先级或提出取消。
4. [分配器](practice/algorithms/) 的 `allocate(snapshot)` 决定每台空闲设备接哪些任务、以何种顺序执行。
5. 平台检查能力和任务归属，调用地面或飞行执行器，收回证据，再进入下一轮。

只比较分配方法时，固定第 1 至 3 项，只替换第 4 项。论文涉及新的运动模型或控制律时，请按架构文档扩展相应执行层。

## 实验边界

`lab` 默认使用离线模型。独立 PX4 软件在环和共用 Gazebo 世界需要分别准备。三个后端都不会连接现场无人机。现场接口面向 Linux 伴随计算机，串口监测只读，飞行需要飞手起飞并单独授权接管。**当前验证覆盖仿真与虚拟串口，尚未完成真实飞控、相机、现场飞行或带电变电站验收。**

原有 [课堂演示与三模式动态对照](practice/oath/README.md)、[历史实验记录](docs/TEST_RESULTS.md) 和 [协作交接](docs/AI_HANDOFF.md) 继续保留。历史文档里写作“Gazebo 实机”的数据属于仿真。
