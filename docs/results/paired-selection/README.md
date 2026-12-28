# 先选点，再开始，期间能否改派？

本轮从 [96140b7](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/96140b7f3a5332f044994732a36527445f333382) 启动一个独立 Gazebo 世界，两台 RB-Watcher 使用 Nav2 和真值定位，PX4 控制带相机的 X500。场景为 `paired`，路网种子 42，按位置判定到点，使用[外置分配器](allocator.py)。[操作步骤和截图](../../SHARED_GOALS.md) · [轨迹回放](../paired-replay.html) · [飞行观测图](flight/8a02a76cd9a149aa8fc332ae2119f4ca/frame.png)

## 预期与实测

| 相对开始时刻 | 试验动作和观察 |
|---|---|
| 开始前 | 三台设备就绪，初选为 G08 + N08。向 `/oath/target` 发布 `robot_map` 坐标 (0, −4)，组合变成 L01 + N01。调度仍暂停，两车和飞机都没有活动任务。 |
| 0 秒 | 发出开始指令。地面 G08 和 L01 分给两辆车，AIR_L01 分给 X500，三项同轮开始。 |
| 三项执行中 | 再向同一话题发布 (−3.2, −3.342)。选择已锁定，未新增 AIR_G08。 |
| 11.8 和 12.012 秒 | 两辆车依次交回相机和激光扫描证据。 |
| 43.4 秒 | AIR_L01 成功。PX4 观测时相对 N01 的 Gazebo 三维位置误差约 0.090 米。随后暂停并释放。 |

[调度日志](events.jsonl) 的时钟从调度器就绪开始，减去 `start` 的 12.6 秒才是上表的相对时间。[两次话题发布](published.txt) 摘自 ROS 2 命令行输出。接受的选择出现一次 `target_selected`，实际投入使用的组合记录在 `shared_goal`。未接受的请求没有生成调度事件。

在 [准备好仿真](../../PX4.md) 后，按[选点指南](../../SHARED_GOALS.md) 操作。若要和这份记录一样使用独立算法，调度器参数中的 `--mode oath` 换为 `--allocator practice/algorithms/matching.py`。想直接确认已提交的数据，在仓库根目录执行下面的命令。

```bash
bash robotnik.sh lab check docs/results/paired-selection --expect G08 L01 AIR_L01
```

本次使用 Xvfb 和软件渲染。RViz 日志里记录了一次 GLSL 采样器链接错误，窗口里可见地图、两车模型、无人机和任务标识。图中启动前使用初版标签，降落时用独立的只读窗口显示改进后的标签。实验覆盖了 ROS 2 选点接口、控制和回执，未测试鼠标事件或实机飞行。`published.txt`、说明、许可和截图为辅助材料，哈希清单覆盖的文件见 [archive.json](archive.json)。

`occupancy.npz` 是修改后的 [Robotnik Automation 变电站地图](https://github.com/RobotnikAutomation/robotnik_simulation/tree/952e23d81aa5fc1dd433ce26cb1030f75139d33a/common/robotnik_simulation_localization/maps/demo_map)。[转换代码](../../../practice/oath/prepare_station.py) 按栅格方向翻转并重编码占据值，以双车仿真的 `robot_map` 为原点参考。保留 [上游仓库许可](Robotnik-LICENSE.txt) 和 [定位包所列许可](Apache-2.0.txt)。这两份许可随地图提供。
