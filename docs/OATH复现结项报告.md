# OATH 异构机器人任务分配复现结项报告

2026 年 11 月 28 日，Antigravity 完成最后一次独立复核。项目看板 OATH-1 至 OATH-6c 全部结项，五套自动化验收与回归脚本通过。最终验收提交为 `f920baa`。复现成果包括独立的取送任务分配实验，以及在 Gazebo 变电站中运行的 ROS 2 双车巡检系统。[最终交接 #011](AI_HANDOFF.md) · [独立验收数据](../practice/results/oath-review-stage6c/audit_6c.json)

## 实际复现了什么

1. **论文算法。** 从 Adaptive Halton 路网计算 Dijkstra 障碍感知距离，依次执行凝聚聚类、簇加权拍卖和 MILP 任务选择与排序。车辆完成一批任务后可以重新竞标，其余车辆继续执行。官方取送配置的 300 对取货点距离与作者 CSV 一致。作者源码模型与补全沿途载荷约束的模型分别验证，两组均完成 25/25。[论文与源码对照](OATH_PAPER_ANALYSIS.md) · [独立实验校验](../practice/results/oath-stage1-20261128-112641/verification.log)
2. **变电站适配。** 两台 RB-Watcher 通过软件配置获得不同能力。普通巡检到点后保存 RGB 图片，特殊巡检由二号车保存激光点云。系统通过 Nav2 执行导航，通过 ROS 2 接收真实动作与采样结果，支持运行中加任务、改优先级、插入障碍及掉线重派。[系统架构、接口与代码映射](ARCHITECTURE.md)
3. **工程扩展。** 项目另外验证了稀缺能力保护模式 `oath_scarcity` 和车辆起点的 0.8 米受限恢复。打分、任务锁、失败重试及扩展模式的审查记录见 [独立审查报告](REVIEW.md)。

## 能向导师汇报的实测结果

| 实验 | 结果 | 说明 |
|---|---:|---|
| 双车离线虚拟取送 | 12/12 | 8 个普通、4 个特殊任务，校验了能力、先取后送与峰值载荷 |
| Gazebo 静态巡检，真值定位对照 | 8/8 | 原版 OATH 为 106.4 仿真秒 |
| Gazebo 动态巡检，真值定位对照 | 9/9 | 原版 OATH 为 96.6 仿真秒，轨迹积分 46.48 米 |
| Gazebo 静态巡检，真实 AMCL | 8/8 | 132.3 仿真秒，Gazebo 位姿积分 52.23 米，零执行失败 |
| Gazebo 长廊巡检，真实 AMCL | 8/12 | 400 秒墙钟预算，最终记录 401.8 仿真秒，6 次执行失败、4 次重派 |

Gazebo 中各模式每个场景只有一次受控试验。八点 AMCL 组的 P03 虽完成采样，二号车的实际停靠位置距目标仍有 1.27 米。十二点长廊的两车定位误差 P95 分别为 3.93 米和 4.65 米。截止时 P06 已失败，P01 待分配，P11 和 P12 在途。[完整实验表](TEST_RESULTS.md) · [动态四模式 CSV](../practice/results/oath-stage6b-20261128/gazebo_dynamic_benchmark.csv) · [定位对照 CSV](../practice/results/oath-stage6c-amcl-20261128/localization_comparison.csv) · [实测轨迹图](../practice/results/oath-stage6c-amcl-20261128/amcl_trajectory_and_error.png)

## 如何重跑、改代码和找证据

在 VS Code 打开仓库根目录 `robotnik-rbwatcher`，从该目录的集成终端运行中文 README 中对应场景的命令。八点 AMCL 闭环可按“验证真实 AMCL 定位”一节重跑。每轮的 `events.jsonl` 记录接单与终态，`trajectory.csv` 保存导航位姿，`samples/` 保存已完成点位的 PNG 或 PCD。[中文启动与操作手册](../practice/oath/README.md) · [八点实跑存证](../practice/results/oath-stage6c-amcl-20261128/eight/samples/)

| 想查看的内容 | 代码或记录 |
|---|---|
| 离线实验入口、异步轮次 | [run.py · main、simulate](../practice/oath/run.py) |
| 图距离与取送 MILP | [core.py · Roadmap、solve_mapd](../practice/oath/core.py) |
| 巡检聚类、拍卖、访问次序 | [inspection.py · InspectionFleet.allocate、inspection_route](../practice/oath/inspection.py) |
| ROS 2 执行衔接 | [宿主算法桥接](../practice/oath/live.py) · [ROS 2 适配节点](../practice/fleet_ws/src/oath_fleet_planner/scripts/oath_station) |
| 每轮改动、问题和复核意见 | [开发记录](PROGRESS.md) · [独立审查](REVIEW.md) · [任务看板](AI_TASKS.md) |

**论文扩展的验证范围。** LTL-D* 已验证 Jazzy 编译、四顶点初始规划及临时修正后的删边绕行。变电站整图导航由 Nav2 执行。在线自然语言解析仍待接入，现有交互通过 `/oath/command` 与 `oathctl` 接收结构化指令。[扩展接口与验证日志](ARCHITECTURE.md) · [OATH 原论文](https://arxiv.org/html/2510.14063v2) · [作者源码](https://github.com/NancyLi02/OATH_Planner)
