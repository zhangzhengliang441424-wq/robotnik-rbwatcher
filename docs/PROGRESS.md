# OATH 开发进度

## 2026-11-28 · 独立验证

- Codex 负责 `practice/oath/` 核心和后续 ROS 2 集成。开发期间的文件锁为 `practice/oath/`。Antigravity 的独立测试及可视化可放在 `practice/oath_review/` 或独立分支，审查反馈追加到 [REVIEW.md](REVIEW.md)。
- 平台已备份至 `../oath-backups/platform-before-oath-20261128-111549/`。原始 OATH 源码已克隆至 `../references/OATH_Planner/`。
- 双车 Gazebo 已实跑四点巡检，P1、P2 保存 PNG，P3、P4 保存 PCD。结果位于 `practice/results/session-fleet-SIoZG882/`。

### 第一阶段实测结果

| 配置 | 完成任务 | 异步分配轮数 | MILP 批数 | 分配墙钟秒 | 求解墙钟秒 | 虚拟完工时间 |
|---|---:|---:|---:|---:|---:|---:|
| 官方配置与作者求解模型 | 25/25 | 22 | 25 | 0.0269 | 0.0577 | 98.40 |
| 官方配置与论文载荷模型 | 25/25 | 11 | 13 | 0.0206 | 0.1286 | 88.64 |
| 双车 A=[1,0]、B=[1,1] 的 8 普通 4 特殊配置 | 12/12 | 8 | 8 | 0.0160 | 0.0131 | 115.77 |

- 官方取货距离 300 对全部与作者 CSV 一致。校验脚本复核了能力匹配、`psi`、`gamma`、评分、先取后送、无重复完成和异步接单。双车配置容量均为 1，有 3 批在逐件交付后累计执行超过一项。例如首批 B 完成 3 项，峰值载荷仍为 1。
- 独立运行没有 ROS Action、Topic 或 Service。时间列包含计算墙钟时间与单位速度模拟出的虚拟完成时间。结果含 Halton 图、任务簇图、能力矩阵、距离矩阵、竞标分数、拍卖与 MILP 顺序、任务池事件及许可证运行日志。 [完整结果](../practice/results/oath-stage1-20261128-112641/) · [校验记录](../practice/results/oath-stage1-20261128-112641/verification.log)
- ROS 2 接入预检已从当前双车地图选出 12 个点，两个真实 Nav2 全局规划器共返回 24 条通过检查的路径。仍需实施真实批次派发、到点采样、动态障碍、接管、RViz 和 Gazebo 对照实验。 [点位与规划结果](../practice/results/oath-stage1-20261128-112300/station-nav-probe.csv)
- 新增 `practice/oath/core.py`、`run.py`、`verify.py`、`probe_station.py`、`requirements.lock` 和中文 README。三个协作文档记录了代码对应关系和证据。操作命令见 [OATH README](../practice/oath/README.md)。

当前文件锁已释放。第一阶段实验进入 Antigravity 独立审查。Git 基线为 `b68f3c3`，实验版本见 Git 提交 `Reproduce OATH allocation and verify live Nav2 task sites`。

复跑 Antigravity 独立脚本后，常规异构分配和异步重聚类通过。针对审查脚本提出的直接传入混合类型任务，`solve_mapd()` 已在入口过滤能力不兼容和不可达项，二次测试只返回 Robot A 可执行的普通任务。独立脚本将 Case 6 的分类和说明写死为初审结论，最终 JSON 中应读取 `6a_solve_mapd_picked_incompatible_task=false`。动态新增、障碍更新、改优先级与故障恢复仍待接入。 [独立测试输出](../practice/results/oath-stage1-20261128-112641/independent-suite.json)

### 第二阶段地图接入预检

从运行中的 ROS 2 地图服务保存了实际 OccupancyGrid，并对已由双车规划器验过的 12 点构建适配栅格的 Halton 图。名义净距取 0.40 米，再加入栅格保守修正。实测 2,412 个顶点、6,347 条边，逐条检查都落在安全自由区域。12 点两两可达，并验证了不在原顶点列表中的位置可以通过无碰撞连线接入图。点位间最大障碍绕行差约 4.28 米。 [地图、距离矩阵及实测结果](../practice/results/oath-station-roadmap-20261128/)

本步新增 `station_roadmap.py`，扩展 `probe_station.py` 保存带原点、方向和分辨率的地图快照，提取 `core.py/Roadmap._build()` 供两种地图共用。普通巡检后两车仍报 `nav=True`。本步验证了实图距离层，真实 OATH 任务批次执行和动态实验仍待验证。文件锁已释放，代码见提交 `Build collision-checked Halton graph from the station map`。
