# 二号车掉线 6 秒，为什么有时反而更快？

把地图、车辆、无人机、11 项任务和发布时间全部固定。只让二号车在一组中从第 2 秒到第 8 秒离线。每个算法都用同一批 20 个路网种子做两遍。**比较的是同一个算法面对中断前后的变化**。图里的飞行和车辆运动都使用离线模型。

## 先读结果

按算法和种子配对，计算“有中断减去全程在线”。正数表示中断后更慢或走得更远。主指标是整批任务完成时间，另看两辆车的总行程。

| 算法 | 在线均值（秒） | 中断均值（秒） | 平均变化 ± 配对差的样本标准差（秒） | 变慢 / 持平 / 变快 | 地面行程平均变化 |
|---|---:|---:|---:|---:|---:|
| 直线最近邻 | 90.400 | 99.625 | +9.225 ± 1.824 | 20 / 0 / 0 | −2.766 米 |
| 路网最近邻 | 90.400 | 99.625 | +9.225 ± 1.824 | 20 / 0 / 0 | −2.766 米 |
| OATH | 71.725 | 90.300 | +18.575 ± 23.786 | 15 / 0 / 5 | +4.226 米 |

![OATH 的 20 组配对变化。二号车掉线后 15 轮变慢，5 轮变快](oath.svg)

OATH 在这组中断实验的平均完工时间仍然最短。它受到的平均影响更大，变化范围也更宽。把平均用时最低与抗中断能力最强分开评价，会得到不同结论。两种最近邻在本批每一对实验中的派单、中断和完成事件相同。要研究直线距离和路网距离为何可能不同，建议在[跨障场景](../../../practice/oath/README.md)中继续比较。

## 再看两个相反的例子

[打开事件表](example-events.csv)，先按种子筛选，再看同一辆车的 `succeeded` 和 `interrupted`。这是在结果出来后选择的最大增时和最大减时两例。中断发生在第 2 秒，模型在 2.5 秒收到取消确认。

**种子 120，慢了 38 秒。** 二号车本来按 P06 → D01 → P08 → P03 的顺序完成任务。中断后它改成 D01 → P08 → P03 → P06。扫描任务 P06 只能由二号车执行，最后才回去做。整轮从 61 秒变为 99 秒。一号车的完成顺序没有变化。

**种子 124，快了 23.5 秒。** 全程在线时二号车最后拍 P02，115 秒结束。中断后 P02 交给速度更快的一号车，在第 70 秒完成。二号车在 91.5 秒完成扫描 P06，整批任务随之结束。这是重新派单改变了路线和最后完成任务的设备。不能据此建议主动让设备离线。

## 自己动手复现

先读 [全程在线配置](../../../practice/experiments/always-online.yaml) 和 [掉线配置](../../../practice/experiments/air-ground.yaml)，观察 `events` 中多出的两行。两个配置的初始任务相同，A08、D01 和 A01 仍分别在 0、4、10 秒发布。[回归测试](../../../practice/oath/tests/test_batch_plan.py) 会检查移除这对在线状态变化后场景是否一致。

完成 [安装](../../EXPERIMENT_GUIDE.md#0-准备一次) 后在项目根目录运行。先只看种子 124 的分配和重派。每按一次回车前，猜一猜下一个任务会交给谁。

```bash
bash robotnik.sh lab run always-online --mode oath --seed 124 --step
```

```bash
bash robotnik.sh lab run air-ground --mode oath --seed 124 --step
```

接着预览完整矩阵。也可以临时加 `--seeds 120 124`，只跑刚才两组案例。

```bash
bash robotnik.sh lab batch --config practice/experiments/batches/outage.yaml --dry-run
```

确认后实际批跑。重复时选择新的输出目录。先打开结果中的 `report.html` 查看同一条件下三种算法的时间线，再按种子算变化。

```bash
bash robotnik.sh lab batch --config practice/experiments/batches/outage.yaml --out practice/results/outage-01
```

```bash
python3 practice/oath_review/outage_effect.py practice/results/outage-01
```

只想核对上表，可以直接读取本目录的汇总数据，无需安装 ROS 或重跑。

```bash
python3 practice/oath_review/outage_effect.py docs/results/outage
```

给统计命令加上 `--svg` 可以把 OATH 各个种子的用时变化保存为上图。输出目录需要存在，请使用新文件名。

```bash
python3 practice/oath_review/outage_effect.py docs/results/outage --svg practice/results/delta-01.svg
```

## 数据和边界

使用 [1d0bbc1](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/1d0bbc1e7b9ad4548e078d8cda570b32b5d0f895) 的新克隆，先提交[实验配置](../../../practice/experiments/batches/outage.yaml)，再运行。20 个种子是同一张地图的路网变化，与上一次使用的 100–119 不重叠。三种分配方法各 40 轮，全部通过，共完成 1,320 项任务、240 架次模拟观测，确认中断 60 次。复核时逐轮检查了 11 个任务编号、任务定义、地图和设备输入、版本、执行回执、时间与里程。批跑与其他仿真共享了计算资源，本表只比较模型时间。

- [批次清单](batch.json) · [逐轮结果](summary.csv) · [各算法均值](by-method.csv) · [配对差值](paired.csv)
- [全部时间线](report.html) 在本地浏览器打开。点算法名展开派单顺序。
- 单独的[统计脚本](../../../practice/oath_review/outage_effect.py) 检查配对、分组和完整性。它使用导出的汇总数字。要独立复核任务回执，需要先重跑批次，再对相应的实验目录执行 `lab check`。

任务规模、任务类型、在线状态改变的时机和速度比例都会影响结论。下一项实验可以固定这批种子，只改变恢复时间，观察在哪些条件下重新派单减少了慢车的拖延。
