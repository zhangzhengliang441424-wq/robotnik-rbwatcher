# 从安装的 Python 程序到同场飞行

2026-12-19，分支提交 [2bc7344](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/2bc7344)，冷启动 `gz-cold-d`。两辆 RB-Watcher 由 Nav2 导航，地面使用仿真真值定位。PX4 v1.16.2 控制 X500，机载下视相机和地面传感器同处一个 Gazebo Harmonic 世界。总共三轮分配，4/4 完成。这里的照片、点云和位置都来自仿真。

| 实验时刻 | 事件 | 可以检查的证据 |
|---:|---|---|
| 0 秒 | 分配 G08 给一号车，L01 给二号车 | [事件](events.jsonl) |
| 12.00 秒 | 一号车拍照，图像灰度标准差 51.67 | [地面照片](samples/oath_e53e80839494456597ef00213d05be46/photo-23600000000.png) |
| 12.10 秒 | 二号车完成初始扫描 | [L01 点云](samples/oath_e95832aec62443eca9a0e0745f85b37c/scan-23600000000.pcd) |
| 12.20 秒 | 程序追加 A08，无人机接单 | [任务程序快照](algorithm.py) 和 [分配器快照](allocator.py) |
| 55.28 秒 | X500 已在 N08 观测、返航、落地并上锁 | [飞行回执](flight/38318e0092934be1887f4eba01b71cc2/observation.json) |
| 55.40 秒 | 航拍图像灰度标准差 40.02，低于 45，程序提出高优先级 R08 | [程序输出](image-decisions.txt) |
| 85.02 秒 | 二号车完成补检 | [R08 点云](samples/oath_f7e256e70f0c4079bf30d5490b1d3044/scan-96600000000.pcd) |

![X500 在 N08 获取的下视相机图像](flight/38318e0092934be1887f4eba01b71cc2/frame.png)

时刻相对第一轮开始。原始 `sim_s` 包含启动时间，以上时刻已减去 11.8 秒。图像规则只演示如何触发复核。回调可能多次读同一张照片，派单实际发生几次以事件中的任务编号和令牌为准。

- [输入与代码摘要](run.json)、[仿真飞控和模型摘要](flight/simulator.json)、[文件完整性清单](archive.json)、[核验结果](audit.json)。
- [地面定位样本](localization.csv)、[误差汇总](localization.json)、[实际到点距离](attempt_positions.csv)。任务结束时三次实际到点距离分别为 0.260、0.267、0.276 米。**定位误差**描述位置估计与实际位置相差多少，**到点距离**描述最终停在离任务目标多远的地方，两者不能混用。
- 执行阶段实际等待约 616 秒。仿真时钟比此处 CPU 渲染环境的墙上时钟慢。全量 ULog、模拟器输出和轨迹保存在测试时的原始目录，随仓库发布的是可离线核验的精简归档。程序输出、说明和许可另附。

## 先复核现有结果

准备 [Python 环境](../../EXPERIMENT_GUIDE.md#0-准备一次) 后在仓库根目录运行。核验时不会运行归档里的算法。

```bash
bash robotnik.sh lab check docs/results/gazebo-program --expect G08 L01 A08 R08
bash robotnik.sh lab trace docs/results/gazebo-program --step
```

## 再自己跑一遍

先按 [PX4 指南](../../PX4.md) 准备 Gazebo。以下命令先固定两个 Python 文件的内容，然后再选择场景和执行环境。

```bash
prog=$(bash robotnik.sh algorithm install practice/oath/programs/image_review.py)
alloc=$(bash robotnik.sh algorithm install practice/algorithms/matching.py)
bash robotnik.sh lab run review --backend gazebo --program "$prog" --allocator "$alloc"
```

原始运行标识 `oath-live-62ba21191824412d86410f79721ff331`。渲染、定位、到点及相机采样会变化，重跑不保证图像像素和时间逐位相同。

## 地图来源

`occupancy.npz` 是修改后的 [Robotnik Automation 变电站地图](https://github.com/RobotnikAutomation/robotnik_simulation/tree/952e23d81aa5fc1dd433ce26cb1030f75139d33a/common/robotnik_simulation_localization/maps/demo_map)。[转换代码](../../../practice/oath/prepare_station.py) 按栅格方向翻转并重编码占据值，以双车仿真的 `robot_map` 为原点参考。保留 [上游仓库许可](Robotnik-LICENSE.txt) 和 [定位包所列许可](Apache-2.0.txt)。这两份许可随地图提供。
