# 一车一张成绩单，区分定位误差和停车距离

同一座 Robotnik 变电站中，两辆 RB-Watcher 和 PX4 X500 同轮接单。一号车拍照 G08，二号车扫描 L01，无人机飞到 N01 完成 AIR_L01。两组的任务与分配都相同。**每种设置只做了一次冷启动**，看的是验证流程和误差量级，不能据此认定某种定位方式更快或更准。

| 地面导航使用的位置 | 完成 | 场景用时 | 调度器地面总里程 | Gazebo 观测总里程 | X500 取图时三维误差 |
|---|---|---:|---:|---:|---:|
| [真值](truth/summary.csv) | 3/3 | 43.444 秒 | 7.047 米 | 7.037 米 | 0.162 米 |
| [AMCL](amcl/summary.csv) | 3/3 | 44.232 秒 | 7.370 米 | 7.831 米 | 0.150 米 |

真值组将仿真位姿用于导航。AMCL 组让车根据里程计、地图和激光估计位置。两组另有一个只读程序，用 Gazebo 位姿与导航估计作对照。飞机使用相同的仿真飞控、传感器和飞行计划。

| 地面定位 | 车辆 | 可对齐样本 / 任务期间采样 | 定位误差第 95 百分位 | 上报完成时距离目标 |
|---|---|---:|---:|---:|
| 真值 | 一号 | 221 / 221 | 0.0043 米 | 0.256 米 |
| 真值 | 二号 | 221 / 221 | 0.0020 米 | 0.272 米 |
| AMCL | 一号 | 221 / 222 | 0.4880 米 | 0.086 米 |
| AMCL | 二号 | 222 / 222 | 0.3929 米 | 0.105 米 |

- **定位误差**看的是车以为自己在哪儿，与仿真器测得的位置相差多远。两条记录的时间差最多 0.20 秒，时间错位本身也会带来小量误差。整个任务包含车辆停下后等待飞机降落的时段，多次采样不等于多次独立实验。
- **到点距离**是任务结束时邻近的仿真实际位置与目标位置之差。Nav2 依据自己收到的估计判断到达，两个实验都使用 `position`，允许停在目标附近 0.30 米。这一次 AMCL 的停车位置更靠近目标，途中误差仍然更大。
- 完成表示取样回执、位置、飞行和任务证据通过了项目核验。没有评估照片对设备的可见性。两轮执行进程统计约 315 和 295 秒，仿真慢于实时。真值组期间还执行了独立的离线运算，不能用这两轮墙上时间给定位算法或机器性能排名。

## 如何复核

2026-12-19，提交 [1e13374](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/1e1337430a47b56d68400e481e58e29d7dde0e01)。逐字段比较两份 `run.json`，唯一不同项是 `platform.truth_map_tf`。两份 `status.json` 的最终任务相同，执行事件里的设备与任务配对也相同。额外核对了生成的 Nav2 配置，真值与 AMCL 使用同一到点规则时规划器和控制器参数相同。

| 先看什么 | 真值 | AMCL |
|---|---|---|
| 输入与软件版本 | [配置](truth/run.json) | [配置](amcl/run.json) |
| 派单、完成时间和图片路径 | [事件](truth/events.jsonl) | [事件](amcl/events.jsonl) |
| 实际停车距离 | [终点表](truth/attempt_positions.csv) | [终点表](amcl/attempt_positions.csv) |
| 地面定位 | [逐点](truth/localization.csv) · [统计](truth/localization.json) | [逐点](amcl/localization.csv) · [统计](amcl/localization.json) |
| 飞行与联合任务 | [核验](truth/audit.json) | [核验](amcl/audit.json) |
| 文件完整性与原始运行编号 | [清单](truth/archive.json) | [清单](amcl/archive.json) |

在仓库根目录完成 `bash robotnik.sh oath-setup` 后，不需要启动仿真就能重新检查两个样本。

```bash
bash robotnik.sh lab check docs/results/localization/truth --expect G08 L01 AIR_L01
bash robotnik.sh lab check docs/results/localization/amcl --expect G08 L01 AIR_L01
```

需要重新执行时，先完成 [PX4 和 Gazebo 准备](../../PX4.md)。第一轮结束后再开第二轮。以下每行只运行一个条件。

```bash
bash robotnik.sh lab batch paired --target L01 --backend gazebo --seeds 42 --modes oath --arrival position --localization truth
bash robotnik.sh lab batch paired --target L01 --backend gazebo --seeds 42 --modes oath --arrival position --localization amcl
```

首次探索时还额外运行过一次使用旧到点规则的 AMCL 仿真，3/3 完成，场景用时 44.032 秒。该次要求车头角度且位置容差为 0.20 米，未纳入上表。

## 地图来源

`occupancy.npz` 是修改后的 [Robotnik Automation 变电站地图](https://github.com/RobotnikAutomation/robotnik_simulation/tree/952e23d81aa5fc1dd433ce26cb1030f75139d33a/common/robotnik_simulation_localization/maps/demo_map)。[转换代码](../../../practice/oath/prepare_station.py) 按栅格方向翻转并重编码占据值，以双车仿真的 `robot_map` 为原点参考。保留 [上游仓库许可](Robotnik-LICENSE.txt) 和 [定位包所列许可](Apache-2.0.txt)。这两份许可随地图提供。
