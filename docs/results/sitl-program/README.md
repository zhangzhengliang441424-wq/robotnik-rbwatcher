# 一个写入版本后实际执行的任务程序

本次是地面运动回放与 PX4 独立软件在环（SIH）。没有启动车辆导航或相机。要看两车一机同场的照片和点云，打开 [Gazebo 接力](../gazebo-review/)。

## 从两项任务变成三项

开局只有 G08 和 L01。[任务程序](algorithm.py) 发现飞机处于就绪的空闲状态后，提出 `one_view`，观察 N08。[匹配分配器](allocator.py) 把它派给具备飞行能力的 `uav_1`。约 49.66 秒时，三个任务全部完成。此次飞控执行用时 48.91 秒，观察点位置估计误差约 0.31 米。SIH 没有独立空间真值或下视相机。两项地面结果是回放回执。

- [事件顺序](events.jsonl) 与 [执行结果](checked-tasks.csv)
- [飞行记录](flight/17dccb0d4fce4f19a5bb257cb36ea3b3/observation.json)，看 `land_mode_seen`、`landed`、`armed` 和 `frame_sha256`
- [输入及代码摘要](run.json)、[PX4 可执行文件和机型摘要](flight/simulator.json) 与 [核验结果](audit.json)

克隆仓库并按 [新手指南](../../EXPERIMENT_GUIDE.md) 准备 Python 环境后可离线复核，无需安装飞控或重新运行归档里的程序。

```bash
bash robotnik.sh lab trace docs/results/sitl-program --step
bash robotnik.sh lab check docs/results/sitl-program --expect G08 L01 one_view
```

用 [算法指南](../../ALGORITHM_GUIDE.md) 中的安装步骤复跑，换一个新的输出目录。三项编号的核验能发现“程序没追加任务，但开局两项都完成”的情况。

## 地图来源

`occupancy.npz` 是修改后的 [Robotnik Automation 变电站地图](https://github.com/RobotnikAutomation/robotnik_simulation/tree/952e23d81aa5fc1dd433ce26cb1030f75139d33a/common/robotnik_simulation_localization/maps/demo_map)。[转换代码](../../../practice/oath/prepare_station.py) 按栅格方向翻转并重编码占据值，以双车仿真的 `robot_map` 为原点参考。保留 [上游仓库许可](Robotnik-LICENSE.txt) 和 [定位包所列许可](Apache-2.0.txt)。这两份许可随地图提供。
