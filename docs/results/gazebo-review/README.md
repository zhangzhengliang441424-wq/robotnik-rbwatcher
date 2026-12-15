# 四项空地接力的原始证据

这是 2026-12-15 在同一个 Gazebo Harmonic 变电站里完成的一次仿真。两辆 RB-Watcher 由 ROS 2 Jazzy 和 Nav2 控制，使用仿真真值定位。X500 由 PX4 v1.16.2 软件在环控制。这里没有实机数据。

[下载交互轨迹地图](../review-replay.html) 后用浏览器打开，可以逐事件查看当时的设备位置与无人机高度。数据取自本轮原始轨迹和同场仿真遥测。

从仓库根目录执行。首次使用先准备 Python 环境，查看时不启动 ROS、Gazebo 或飞控，也不加载样例算法。

```bash
bash robotnik.sh oath-setup
bash robotnik.sh lab trace docs/results/gazebo-review --step
bash robotnik.sh lab check docs/results/gazebo-review
```

回车看下一次变化，输入 `c` 连续查看，输入 `q` 退出。核验结果应为 4 项完成、4 次执行、0 次失败。下表时间以第一轮派单为零点，单位为仿真秒。

| 时刻 | 观察到的事件 | 证据 |
|---:|---|---|
| 0.00 | 一号车接到 G08，二号车并行执行 L01 | [首轮分配与执行令牌](events.jsonl) |
| 11.80 | 一号车完成拍照，程序追加 A08，无人机接单 | [G08 地面照片](samples/oath_08330c99081c45bbb07411ebd4d84cb6/photo-70800000000.png) |
| 12.20 | 二号车完成第一份点云 | [L01 点云](samples/oath_c047ce06cb844115a2c080af7ab9f8e2/scan-71000000000.pcd) |
| 55.31 | 无人机已拍照、返航、落地并上锁 | [A08 飞行回执](flight/28a61cb71bdf499cbf381d3ef3135784/observation.json) |
| 55.40 | 程序检查 A08 与 G08 的关联，追加 R08，二号车接单 | [任务程序快照](algorithm.py) |
| 85.17 | 二号车完成补扫 | [R08 点云](samples/oath_51fe45ce3b3e4ff3adc6846cfbcea4f9/scan-144000000000.pcd) |

![N08 上方约 11 米的 X500 下视相机原始仿真帧](flight/28a61cb71bdf499cbf381d3ef3135784/frame.png)

目标坐标为 `(-4.71, -3.00, 11.00)` 米，取图时 Gazebo 记录到 `(-4.798, -3.059, 10.973)` 米。三维距离约 0.109 米。飞控估计位置对应的误差约 0.054 米。两者分别保存在 [核验报告](audit.json)。该帧是仿真相机输出，示例没有训练缺陷识别模型。

[运行配置](run.json) 和 [文件校验清单](archive.json) 用于追溯这一次运行。归档把证据引用改为相对路径，保留了 [分配器快照](allocator.py) 和 [飞行计划](flight-plan.json)。这是第一版记录格式，复跑请使用仓库内的 `review` 场景。原始 ROS 日志、完整遥测和 ULog 体积较大，未放入本目录。
