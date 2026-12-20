# 先看一个任务，再核对一轮实验

**只看飞机**　[变电站两架次](drone-station/)包含原图、地面双车和空中传感器快照、可下载的轨迹表。[用航拍图找车](drone-camera/)包含另一次飞行和 135 组同步传感器数据。[独立 PX4 SIH](drone-sih/)只使用遥测。先读[分步指南](../DRONE.md)，用 `drone check` 核查。这三组没有运行任务分配器，单独统计。

**看车机协同**　先看 [车拍照 → 无人机复核 → 第二辆车补扫](gazebo-review/)。点进对应任务，查看照片和激光扫描。想研究分配算法，继续看[二号车掉线的 20 组对照](outage/)。想把自己的程序接进来，看[图像触发的复核](gazebo-program/)。

## 可回放、可核验的调度实验

下表包含 7 次独立实验，共 31 项任务。各行使用不同的程序、时钟或定位条件，不应把完工时间直接排序。HTML 文件在 GitHub 上请下载原始文件，用本地浏览器打开，无需联网。回放支持拖动时间、选择事件和查看飞行高度。

| 研究问题 | 原始归档 | 完成 | 先看这里 |
|---|---|---|---|
| 一张车载照片如何触发空地接力 | [地面与空中复核](gazebo-review/) | 4/4 | [回放](review-replay.html) · 找 G08 和 A08 |
| 掉线的车辆何时重新接单 | [动态中断重派](gazebo-dynamic/) | 11/11 | [回放](dynamic-replay.html) · 找第 2 秒的 P06 |
| 自己的程序可以读图后派车吗 | [程序与分配器](gazebo-program/) | 4/4 | [任务程序](gazebo-program/algorithm.py) · [分配器](gazebo-program/allocator.py) |
| 不开整座电站能否测试飞控 | [独立 PX4](sitl-program/) | 3/3 | 地面按模型回放，飞机使用 PX4 软件在环 |
| 保持到点规则，用真值定位 | [真值组](localization/truth/) | 3/3 | [两车的位置误差](localization/truth/localization.json) |
| 同一个目标改用 AMCL | [AMCL 组](localization/amcl/) | 3/3 | [两种定位的对照](localization/) |
| 启动后再选一个目标会怎样 | [地图选点](paired-selection/) | 3/3 | [选点截图](paired-rviz.png) · [运行截图](paired-running.png) · [回放](paired-replay.html) |

除独立 PX4 这一行，其余 6 轮都在同一个 Gazebo 世界内运行 Nav2 双车和 PX4 X500。所有结果均来自模拟环境。

## 自己检查一轮

先按[新手指南](../EXPERIMENT_GUIDE.md#0-准备一次)准备 Python 环境。在仓库根目录运行下面的命令，不需要 ROS、Gazebo 或飞控。

```bash
bash robotnik.sh lab check docs/results/paired-selection --expect G08 L01 AIR_L01
```

1. 在 [run.json](paired-selection/run.json) 核对配置、分配器版本、后端和种子。
2. 在 [events.jsonl](paired-selection/events.jsonl) 找到 `executing`，按同一个 `token` 找到 `succeeded`。任务重派时会出现新编号。
3. 在 [checked-tasks.csv](paired-selection/checked-tasks.csv) 读出完成时间和证据文件的位置。打开 [audit.json](paired-selection/audit.json) 核对完成数和观测误差。

[归档回归测试](../../practice/oath/tests/test_published_runs.py) 随 `bash robotnik.sh oath-test` 执行。它只读核查上述 7 份归档的输入、任务集合、执行记录、传感器文件和飞行回执。哈希可以检查文件是否与记录一致，不能证明一次实体飞行发生过。

## 批次数据和失败记录

- **复测日志**　[完整输出、所用提交和重跑命令](verification/)

- **原论文**　[多机器人取送货结果](mapd-runs.csv) · [核验摘要](mapd-audit.json) · [建模差别](../PLATFORM_RESULTS.md)
- **分配算法**　[第一批离线时间线](model-report.html) · [换 20 个种子的 160 轮](roadmap-runs.csv) · [只改变掉线事件的 120 轮](outage/) · [原三种 Gazebo 对照](gazebo-legacy.csv)
- **飞控与通信**　[5 次冷启动](sitl-fresh.json) · [其中一次失败的飞控日志](sitl-failed-px4.txt) · [只读串口检查](serial-pty.json) · [虚拟串口写超时](companion-bench/timeout.txt) · [联合接口测试](companion-bench/joint.json)

历史文档提到的 `practice/results/` 是各次实验所在机器的本地目录，Git 默认忽略。以上材料是本分支随代码提交的归档和选取的统计数据。更多运行条件与局限见[复核说明](../PLATFORM_RESULTS.md)。
