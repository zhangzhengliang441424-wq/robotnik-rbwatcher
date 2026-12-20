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

---

## 2026-11-28 · Antigravity 独立审查与里程碑盘点

### 1. 各模块状态矩阵（严格区分状态）

| 模块 / 阶段 | 当前状态 | 真实证据路径 | 说明 |
|---|---|---|---|
| **原双车变电站基础平台（`station_fleet`）** | `[已验证]` | `practice/results/session-fleet-SIoZG882/`、`verify-ea984049af6d/` | 双车 Gazebo 启动、四点固定巡检、联合复核工单与单任务下线对照均已实测通过。 |
| **OATH 论文与官方源码分析** | `[已验证]` | [docs/OATH_PAPER_ANALYSIS.md](OATH_PAPER_ANALYSIS.md) | 已完成 Eq. (4)–(10)、Algorithm 1–2、8 大模块映射及 8 项论文-源码差异核验。 |
| **Stage-1 离线核心复现（`practice/oath/`）** | `[已验证]`（静态/异步） / `[待修复]`（动态事件） | `practice/results/oath-stage1-20261128-112300/` | Case 1、Case 5、Case 6a 已通过；Case 2/4/6b 未实现，Case 3 缺动态障碍/缓存清理且 `CostMapClusterer` 遇 `inf` 崩溃（见 [REVIEW.md](REVIEW.md)）。 |
| **独立测试与复核体系（`practice/oath_review/`）** | `[已验证]` | [practice/oath_review/test_oath_cases.py](../practice/oath_review/test_oath_cases.py)、[summary.json](../practice/results/oath-review-stage1/summary.json) | 独立验算全图零穿墙边、矩阵指标、竞标公式、子集防重与 Case 1–6 现状。 |
| **变电站 12 点位 Nav2 可达性预检** | `[已验证]` | `practice/results/oath-stage1-20261128-112300/station-nav-probe.csv` | `probe_station.py` 提取 12 个站内巡检点，双车 `ComputePathToPose` 24 条路径均有效。 |
| **Stage-2 ROS 2 调度器与变电站适配器** | `[待验证 / 下一步开发]` | 架构见 [ARCHITECTURE.md](ARCHITECTURE.md) | 需解决速度异构、纯巡检任务适配、容器求解器通信、Case 2/3/4/6 闭环与统一交互服务。 |
| **Gazebo + RViz 可视化与对照实验评测** | `[设计冻结 / 待实现]` | [ARCHITECTURE.md](ARCHITECTURE.md)、[EXPERIMENT_PLAN.md](EXPERIMENT_PLAN.md) | 待 Codex 稳定 Stage-2 接口后，由 Antigravity 在 `practice/oath_review/` 实现只读可视化与实验评估。 |

### 2. 待解决关键问题（摘要）

1. **R1（P1）**：`run.py` 固定 `max_batch=3` 导致 `two-paper`（`capacity=1`）单轮串联 3 任务，Stage-2 需支持按速度/容量独立控制批次上限。
2. **R2（P1）**：`Roadmap` 缺少动态障碍更新、`add_task` 与 `@lru_cache.cache_clear()`，且需保护 `CostMapClusterer` 不因 `inf` 崩溃。
3. **R3（P1）**：Stage-1 尚未支持 Case 2（动态加任务）、Case 4（改优先级）与 Case 6b（失败重入池）。
4. **R4（P1）**：变电站集成需补充车速权重（0.50 vs 0.25 m/s）、无物理送货点的巡检任务模式及容器端 MILP 求解桥接/备选后端。

### 3. 下一阶段协同开发顺序（`OATH-2` -> `OATH-5`）

1. **`OATH-2`（交由 Codex）**：修复 `practice/oath/`（R1/R2/R3：动态增点、动态障碍+缓存失效、优先级、失败回调、`max_batch`/速度参数化）并建立纯巡检+变电站 5 cm 栅格适配测试。
2. **`OATH-3`（交由 Codex）**：在 `practice/fleet_ws/src/oath_fleet_planner/`（或适配层）完成 ROS 2 实时调度、Nav2 执行闭环、状态广播话题与统一交互服务（复用 `robotnik.sh start fleet`）。
3. **`OATH-4`（交由 Antigravity，独立目录 `practice/oath_review/`）**：接入 RViz `MarkerArray` 分层可视化节点与 `Case 1–6` Gazebo 端到端独立验收脚本。
4. **`OATH-5`（双方协同）**：按 [EXPERIMENT_PLAN.md](EXPERIMENT_PLAN.md) 运行 `euclid_nearest`、`dijkstra_nearest`、`oath_3stage` 三组对照实验并生成科研对比报表。

复跑 Antigravity 独立脚本后，常规异构分配和异步重聚类通过。针对审查脚本提出的直接传入混合类型任务，`solve_mapd()` 已在入口过滤能力不兼容和不可达项，二次测试只返回 Robot A 可执行的普通任务。独立脚本将 Case 6 的分类和说明写死为初审结论，最终 JSON 中应读取 `6a_solve_mapd_picked_incompatible_task=false`。动态新增、障碍更新、改优先级与故障恢复仍待接入。 [独立测试输出](../practice/results/oath-stage1-20261128-112641/independent-suite.json)

### 第二阶段地图接入预检

从运行中的 ROS 2 地图服务保存了实际 OccupancyGrid，并对已由双车规划器验过的 12 点构建适配栅格的 Halton 图。名义净距取 0.40 米，再加入栅格保守修正。实测 2,412 个顶点、6,347 条边，逐条检查都落在安全自由区域。12 点两两可达，并验证了不在原顶点列表中的位置可以通过无碰撞连线接入图。点位间最大障碍绕行差约 4.28 米。 [地图、距离矩阵及实测结果](../practice/results/oath-station-roadmap-20261128/)

本步新增 `station_roadmap.py`，扩展 `probe_station.py` 保存带原点、方向和分辨率的地图快照，提取 `core.py/Roadmap._build()` 供两种地图共用。普通巡检后两车仍报 `nav=True`。本步验证了实图距离层，真实 OATH 任务批次执行和动态实验仍待验证。文件锁已释放，代码见提交 `Build collision-checked Halton graph from the station map`。

### OATH-2b · 审查整改和实测

- 批次上限可用 `--max-batch` 独立设定，载荷容量依旧约束沿途的瞬时装载量。12 个离线任务以批次上限 1 重跑全部通过，共 11 轮，路网虚拟完工时间 106.93 秒。默认上限 3 的原容量测试保留，仍完成 12 个任务。验证器依据运行元数据检查批次上限和评分常数。
- 变电站动态内核支持加任务和锚点、实体障碍更新所用的几何裁剪与缓存清除、优先级、掉线和故障回流。无限距离不传给凝聚聚类。两车速度计入竞标和 MILP 路线时间，纯巡检采用开放路线，使用 SciPy HiGHS。两张线上栅格坐标及内容独立核对，相异单元为 0。 [离线回归](../practice/results/oath-regression-20261128-114114/) · [地图一致性检查](../practice/results/oath-stage2-smoke/aligned-map.log)
- 核心提交 `c229799`，单车可用时的有界重试提交 `3c72583`。修改范围在 `practice/oath/`，开发自测通过并释放文件锁。

### OATH-3 · ROS 2 执行闭环

- 以 `8130502` 提交 ROS 2 适配及原调度器执行租约。已编译 `station_fleet` 与 `oath_fleet_planner`。 `/oath/command`、`/oath/status`、`/oath/roadmap` 的接口见架构文档。
- Gazebo 四点巡检完成 4/4。校验了 3 个并行派发事件和每次成功的实际传感器产物，共 3 张 PNG、1 份 PCD。特殊任务只给二号车。 [四点结果](../practice/results/oath-live-20261128-114129-CAOUHEgQ/verification.log)
- 第二轮实测在运行中加了一项特殊任务并提高优先级。下线的一号车取消 P1 后释放令牌，二号车先完成旧目标，随后执行高优先级新增任务，再接手 P1。一号车停在 P1 附近时影响了另一车到位，恢复后派一号车到 `ClearA` 清出空间，二号车获得导航与采集成功反馈。总计完成 5 项，P3 受阻保留在 blocked。 [动态任务结果](../practice/results/oath-live-20261128-114237-0fErTtza/checked-tasks.csv)
- 通过 Gazebo 实体生成接口注入 0.6×0.6 米障碍后，两辆车的全局 Nav2 障碍层分别报告 11 和 16 个致命代价单元，同步 OATH 几何更新后 P3 在分配前被判为受阻。此轮验证障碍感知和不可达过滤。完全封堵与可绕行的动态改路需要分别做对照。 [代价地图实测](../practice/results/oath-live-20261128-114237-0fErTtza/gazebo-obstacle-costmap.log)
- 默认 12 点 OATH 实验从新世界启动，等待两车就绪后派发。 [运行目录](../practice/results/oath-live-20261128-114522-Q4HNNfJm/)

---

## 2026-11-28 · Antigravity Stage-2 独立复核、`OATH-4` 节点与变电站基准进展

- **Stage-2 动态核心独立核验（`[已验证]` 5/6 通过 + `[已复现缺陷]` 1 项）**：
  - [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py) 在变电站 12 点真实栅格图上跑通 Case 1（12/12）、Case 2（动态增点 + 锚点重连）、Case 3（障碍裁剪 + 走廊绕行 `@lru_cache` 失效验证）、Case 5（异步重聚类）及 Case 6（不兼容、失败 3 次上限与扩展掉线接管）；但在 **Case 4b** 实证复现 `inspection.py` L235–254 的 `top_priorities` 双空闲车饥饿缺陷（`R7`）。
- **3 模式变电站离线对照与实机日志审计（`[已验证]`）**：
  - [benchmark_station.py](../practice/oath_review/benchmark_station.py) 产出静态/动态 12 点场景下的 5 组配置×8 项指标实测对照表（[benchmark_station.csv](../practice/results/oath-review-stage2/benchmark_station.csv)），并揭示 12 点长廊 + 慢速通才瓶颈下 `OATH` 与 `dijkstra_nearest` 的倒挂现象（`R9`）。
  - [analyze_live_run.py](../practice/oath_review/analyze_live_run.py) 对 3 组实机运行交叉验证轨迹里程零误差及 4/4、5/5 `.png/.pcd` 真实验证，并在 `114522`（12 点 Gazebo `0/12` 中止）中定位 `robot` 停出路网边界导致 **Round 5–68 空转轮次**（`R8`）与 DWB 局部规划中止证据。
- **`OATH-4` RViz 可视化模块已就绪（`[已验证]` 离线与 ROS 2 消息序列化 / `[待验证]` 实机联调画面）**：
  - 在 `practice/oath_review/` 完成无侵入只读观察者 [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py)（订阅 `/oath/roadmap` 与 `/oath/status`，输出 7 个分层 `MarkerArray`）与 [oath_viz.rviz](../practice/oath_review/oath_viz.rviz)，并通过 [test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py) 及容器内 Jazzy `MarkerArray` 序列化验证（[rviz_viz_test.json](../practice/results/oath-review-stage2/rviz_viz_test.json)）。
- 完整发现与修复建议已追加至 [REVIEW.md · 报告 #002](REVIEW.md)、[TEST_RESULTS.md](TEST_RESULTS.md) 及 [AI_HANDOFF.md · 交接 #004](AI_HANDOFF.md)。

---

## 2026-11-28 · Antigravity 接管收口（`OATH-2b` / `OATH-3` / `OATH-4` / `OATH-5` 闭环达成）

- **Codex 修复与遗留试验接管**：在 Codex 提交 `a03d493`（分层高优拍卖与防空转）、`460ef9d` & `031b476`（`truth_map_tf:=true` 定位诊断与 `PositionGoalChecker`）后接管收尾。首先在 `HEAD` 上复验 [test_inspection.py](../practice/oath/test_inspection.py) 与 [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)，**Case 1–6 全数 6/6 PASS**（`R7`/`R8`/`R10` 修复闭环确认）。
- **Gazebo 8 点到点联调收口**：通过日志排查定位 `P07`/`P01`/`P02` 在 `120716`（7/8）与 `121155`（6/8）失败的联合容差及 3D 激光外延根因；将 [navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) `truth_map_tf` 容差收紧为 `SmacPlanner2D tolerance=0.15` + `PositionGoalChecker xy=0.30`（总上限 `0.45 m < 0.55 m`），并在 [station-eight.csv](../practice/oath/fixtures/station-eight.csv) 将受激光外缘阻塞的 3 个点微调至相邻主通道安全区。
- **`OATH-4` RViz 实机验收（`[已验证]`）**：实测运行中 [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py) 在 `rb-fleet` 容器发布 `/oath/viz/{roadmap,obstacles,clusters,tasks,robots,assignments,hud}` 全部 7 个话题并由独立订阅探针逐一捕获（`all_7_received: true`）。
- **`OATH-5` 8 点 Gazebo 三模式受控实跑对照完成（`[已验证]`）**：在完全相同初始位姿、速度、`station-eight.csv` 与 `truth_map_tf:=true` 配置下完成 `euclid_nearest`（`98.0 s / 46.30 m`）、`dijkstra_nearest`（`102.2 s / 50.58 m`）和 `oath`（`106.4 s / 50.58 m`），三者均达成 **8/8 完成、0 失败、8/8 `.png/.pcd` 非空存证、0.0 m 轨迹核验误差**；汇总报表见 [gazebo_benchmark_8pt.csv](../practice/results/oath-review-stage2/gazebo_benchmark_8pt.csv)，全部交接清单已写入 [AI_HANDOFF.md · 交接 #005](AI_HANDOFF.md)。

## 2026-11-28 · OATH-6a 动态 Gazebo 对照

沿用交接 #005 已定标的八点地图与 `truth_map_tf:=true`。用同一套仿真相对时间触发物理路障、加单、优先级提升、下线及恢复。三组从同样的出生点冷启动，各处置 9 个任务。脚本为 `practice/oath/run_gazebo_dynamic.py`，事件表为 `practice/oath/fixtures/dynamic-events.json`，核心提交 `1126927`。

| 方法 | 完成 | 仿真秒 | 实际轨迹里程 | 执行失败 |
|---|---:|---:|---:|---:|
| 欧氏距离最近点 | 9/9 | 116.2 | 52.79 m | 0 |
| Dijkstra 距离最近点 | 9/9 | 133.0 | 60.80 m | 0 |
| OATH | 9/9 | 96.6 | 46.48 m | 0 |

三组均校验 9 个传感器文件，轨迹积分与汇总里程交叉核验误差为 0。每组发生一次中断后重派，跨车改派数均为 0。新增高优先级 D01 均由二号车执行，从入池到派单 6.3 仿真秒。物理路障实际应用在 16.10–17.04 仿真秒。注入前观测区域无致命代价，注入后每组至少一台车的 Nav2 障碍层检测到。离线图的 36 对目标中有 7 对成本上升，最大增量 1.32 m，36 对保持连通。

当前只有每种方法各一次，结果适用于该复合事件时间表。静态八点与动态九点的工作量有差异。进入稀缺感知消融与长距 AMCL 前，先在本结果上独立审查。

[动态对照 CSV](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_benchmark.csv) · [时间和代价地图核验](../practice/results/oath-stage6a-dynamic-20261128/verified-dynamic-events.json) · [对比图](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_comparison.png)

### `OATH-6a` 独立审计复核回执（Antigravity Review #003 · `[已验证通过]`）

- 独立编写并运行 [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py) 对上述 3 组动态实机目录进行全量交叉审计（报告保存至 `practice/results/oath-review-stage6a/audit_6a.json`，`all_passed: true`）：
  1. 8 项指标与 CSV `csv_mismatches: {}`、轨迹积分误差 `0.0 m`、`9/9` `.png/.pcd` 全数非空；
  2. 5 条外部事件跨模式 `req_skew_s == 0.0`、`ack_skew_s <= 0.94 s`，`robot` 在 `rel=37.1 s` 中断的 `P02` 严格在旧令牌终止后再于恢复时配发新令牌（`token_order_violations: []`）；
  3. 障碍物注入使 11 命名点 55 对 Dijkstra 距离中有 **9 对上升**（最大 `P07 <-> P08` **`+1.3209 m`**），且解释了 `oath` 组 `costmap-after`（`robot=0, robot_2=40`）因 `robot` 当时已在南缘 `P02` 而未过西北通廊的物理成因。
- 同日重跑 `test_inspection.py` 与 [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)（**6/6 PASS**），正式关闭 `OATH-6a`（`DONE`）并在 [AI_HANDOFF.md · 交接 #007](AI_HANDOFF.md) 激活 **`OATH-6b`（`READY_FOR_CODEX`）**。

## 2026-11-28 · OATH-6b 稀缺能力消融

完成交接 #007。新增 `oath_scarcity`。同一连通分量内按类型聚类，在有独占待分配任务、且普通任务存在其他在线可达供应者时，通才车对普通簇的低分竞标代价乘 4。任务分配后或其他车辆不可用时回落到 1。算法提交 `806d224`。对比 `d6b7734` 的运行输出，旧三模式各 20 项确定性离线指标逐项相等。Antigravity 动态用例 6/6 通过。新增回归覆盖分簇、稀缺优先、收尾协同、掉线和离图兜底。R12 的代价地图探针可跳过 stdout 尾部警告并复读 JSON。

| 场景 | 指标 | 原版 OATH | 稀缺感知 |
|---|---|---:|---:|
| 离线静态 12 点 | 虚拟完工秒 | 324.38 | 289.44 |
| 离线静态 12 点 | 快车空闲秒 | 128.04 | 64.16 |
| 离线静态 12 点 | 通才车完成的普通任务 | 2 | 0 |
| Gazebo 静态 8 点 | 完工仿真秒 | 106.4 | 116.9 |
| Gazebo 静态 8 点 | 特殊任务平均派单等待秒 | 28.7 | 6.3 |
| Gazebo 动态 9 点 | 完工仿真秒 | 96.6 | 106.4 |
| Gazebo 动态 9 点 | 特殊任务平均派单等待秒 | 28.47 | 16.10 |
| Gazebo 动态 9 点 | 快车空闲秒 | 27.3 | 0.7 |
| Gazebo 动态 9 点 | 高优先级新增 D01 实际派单等待秒 | 6.3 | 35.0 |

新模式 Gazebo 静态 8/8、动态 9/9，17 个 PNG/PCD 逐项解码有效，执行失败为 0，里程交叉核验误差为 0.0 m。动态 5 个事件都确认，同一时间表已与三组存档复核。通才车普通任务静态由 2 个减到 1 个，动态由 2 个减到 0 个。动态 D01 入池时二号车已经承接另一项特殊任务，旧任务继续运行，D01 的等待增加。实际总里程静态 52.14 m、动态 56.80 m，高于该场景原版 OATH 的 50.58 m、46.48 m。各 Gazebo 模式每个场景一轮。

[离线四模式](../practice/results/oath-stage6b-20261128/offline/offline_12site.csv) · [Gazebo 静态四模式](../practice/results/oath-stage6b-20261128/gazebo_static_benchmark.csv) · [Gazebo 动态四模式](../practice/results/oath-stage6b-20261128/gazebo_dynamic_benchmark.csv) · [动态 D01 分项](../practice/results/oath-stage6b-20261128/dynamic_event_comparison.json) · [对比图](../practice/results/oath-stage6b-20261128/scarcity_gazebo_tradeoffs.png)

### `OATH-6b` 独立审计复核回执（Antigravity Review #004 · `[已验证通过]`）

- 编写并运行 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) 对离线 12 点、Gazebo 静态 8 点与动态 9 任务四模式对照表全量复算核验（报告保存至 `practice/results/oath-review-stage6b/audit_6b.json`，`all_passed: true`）：
  1. 原版三模式 `euclid_nearest` / `dijkstra_nearest` / `oath` 行为零回归，`oath_scarcity` 在离线 12 点较 `oath` 使虚拟完工 `-10.8%`、快车空闲 `-49.9%`、通才误接 `2 -> 0`；
  2. Gazebo 静态（`8/8`、`116.9 s`、特殊派单均待 `-78.0%` 至 `6.3 s`）与动态（`9/9`、`106.4 s`、特殊派单均待 `-43.4%` 至 `16.1 s`、快车空闲 `0.7 s`、通才误接 `0`）均达成 `csv_mismatches: {}`、轨迹误差 `0.0 m`、`17/17` 传感器证据非空、动态 `token_order_violations: []` 且与 `dynamic_event_comparison.json` 精确匹配；
  3. 同步解析出静态 `P04` 的 `R13`（慢速通才尾单锁定）及动态 `D01` 非抢占租约占用的准确机制，重跑全部 3 套离线/动态回归均全数 PASS；现正式关闭 `OATH-6b`（`DONE`）并在 [AI_HANDOFF.md · 交接 #009](AI_HANDOFF.md) 激活 **`OATH-6c`（`READY_FOR_CODEX`）**。

## 2026-11-28 · OATH-6c 路网恢复与真实 AMCL 评估

按交接 #009 完成起点恢复和两轮 Gazebo 定位评估。算法提交 `9ceebd0`，AMCL 观测与启动脚本提交 `0e88537`。原生站内执行仍走 `/{robot}/navigate_to_pose` 和现有采样链路。实验为 `oath`、单次批量 1，真实配置为 `truth_map_tf:=false long_routes:=true`。两车 AMCL 的 `tf_broadcast` 都是 true，节点列表中没有真值 TF 发布节点。Gazebo 真值由独立只读观测器记录。

| 场景 | 完成/总数 | 仿真秒 | TF 轨迹米 | Gazebo 实际轨迹米 | 执行失败 / 重派 | 已核验文件 |
|---|---:|---:|---:|---:|---:|---:|
| 八点，以 Gazebo 位姿校正 TF，历史对照 | 8/8 | 106.4 | 50.58 | — | 0 / 0 | 8 |
| 八点，AMCL | 8/8 | 132.3 | 48.03 | 52.23 | 0 / 0 | 8 |
| 十二点，AMCL，到时限停止 | 8/12 | 401.8 | 322.34 | 226.87 | 6 / 4 | 8 |

- 八点在相同点位和出生点上完成。与历史对照相差 25.9 仿真秒。两种现有启动配置的 Nav2 终点容差和 goal checker 也不同，因此这次对照反映的是整套配置的差异。真实 AMCL 八点轨迹的位置误差 P95 为一号车 0.38 m、二号车 1.48 m。二号车在 P03 导航与存证返回成功时，Gazebo 测得实际停靠距目标 1.27 m。
- 十二点在 400 s 墙钟预算之后停止，读出的最后状态为 401.8 仿真秒。P06 三次因目标被判为致命代价而失败。P11 首次因目标致命代价失败，随后由一号车接手。P01 一次以 `Start occupied` 结束，截止时仍待分配。P03 曾因局部控制器拿到 0 个路径点而中止，后续已重试完成。结束时 P11、P12 仍在执行。两车误差 P95 分别为 3.93 m 和 4.65 m，最大为 4.79 m 和 5.30 m。Nav2 日志确认了代价地图与控制器报告的故障，当前证据无法对各导航故障的成因按 AMCL、动态激光和其他参数进行单独归因。
- 第一阶段的任务点和 Halton 路网继续用原碰撞判定。巡检车辆可从已知空闲的净距边缘，在 0.8 m 内恢复至可连通路网顶点，并为首段计费。两轮 Gazebo 没有实际使用恢复起点派单。单测已验证半径内派单、费用、越半径拒绝、未知和占据格拒绝、薄障碍检查及动态障碍缓存失效。
- `test_inspection.py` 全部通过，`test_oath_dynamic.py` 六项通过，`verify_dynamic_6a.py` 与 `verify_scarcity_6b.py` 均为 `all_passed=true`。八点、十二点两轮的全部 16 个采样文件解码成功，实际完成与活动令牌均复核一致，TF 里程复算误差为 0.0 m。中止时记录了尚未完成的执行令牌。两轮容器和观测进程均已按试验脚本退出。
- LTL-D* 已检查公开源码并通过部分离线验证。Jazzy 上编译了 `ltl2ba` 和作者消息包，四顶点用例生成了初始计划。原版删边和改边权都出现空队列异常，临时副本加退出条件后通过删边绕行和任务顺序验收。该验证在隔离容器内进行。变电站的 LTL-D* 接入与 LLM 在线解析尚未完成，接口边界及日志见 [ARCHITECTURE.md](ARCHITECTURE.md)。

[定位对照 CSV](../practice/results/oath-stage6c-amcl-20261128/localization_comparison.csv) · [轨迹与误差图](../practice/results/oath-stage6c-amcl-20261128/amcl_trajectory_and_error.png) · [八点实跑](../practice/results/oath-stage6c-amcl-20261128/eight/) · [十二点实跑](../practice/results/oath-stage6c-amcl-20261128/twelve/) · [令牌与传感器核验](../practice/results/oath-stage6c-amcl-20261128/evidence_audit.json) · [重跑命令](../practice/oath/README.md#验证真实-amcl-定位)

### `OATH-6c` 独立审计复核回执与 OATH 复现主线结题（Antigravity Review #005 · `[已验证通过]`）

- 编写并运行 [verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py)（落盘 `practice/results/oath-review-stage6c/audit_6c.json`，`all_passed: true`）并全量重跑 `test_inspection.py`、[test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)（6/6）、[verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py) 与 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py)，全部 PASS：
  1. 确认双车真实 AMCL（`/robot/amcl`、`/robot_2/amcl`，无真值 TF 节点），原始 `localization.csv` 对齐误差/真值里程与 `summary.json`/`localization_comparison.csv` 零偏差，8 点 AMCL `8/8`（P95 `0.38 m` / `1.48 m`）、12 点 AMCL 到限 `8/12`（P95 `3.93 m` / `4.65 m`、`6` 败/`4` 重派/`1` 跨车接手 `P11`、`P06` 终败、截止活跃令牌 `P11`/`P12`、`16/16` 非空 PNG/PCD 及 Nav2 失败日志行）全部实证吻合；
  2. 独立校验 `Roadmap.recovery_start()` `0.8 m` 有界已知自由带吸附（`0.6925 m` 成功，越界/占据/动态遮挡拒绝）与 `LTL-D*` 隔离 4 顶点验证范围（变电站实际由 Nav2 局部重规划执行，LLM 前端未接在线 API）；
  3. 现正式关闭 **`OATH-6c`（`DONE`）** 并在 [AI_HANDOFF.md · 交接 #011](AI_HANDOFF.md) 记录整个 OATH 变电站双车协同巡检复现项目结项验收回执（`OATH-1`–`OATH-6c` 全部完成，核心边界诚实保留）。

### 2026-12-03 · OATH-7a 开工前地图复核

基于交接 #012 的十点坐标和 `practice/results/oath-station-roadmap-20261128/occupancy.npz`，对 45 条点对线段按不超过 0.05 个栅格间距采样，按地图原点与分辨率向下取整索引。十个端点的最小栅格净距为 1.166 m。穿过占据格的点对为 25/45（55.6%）；若按距非自由格不超过 0.50 m 计阻断，则为 32/45（71.1%）。两种口径分别描述设备遮挡和带净距限制的通行。按直接穿过占据格的验收口径，至少需要 30/45 对才达到 65%。下一步由 Codex 微调候选点并复核首轮四簇成员数，之后再进入 Gazebo 标定。此次只核查静态地图，7a、7b 仍待开发。

### 2026-12-03 · OATH-7 障碍场景开发与宿主回归

已调整 P01、P03、P08、P09，最大位移约 0.67 m。对正式十点夹具复算，占据格直线遮挡为 30/45（66.7%）。离线 StationRoadmap 使用 0.40 m 净距参数和 2400 个样本；首轮巡检版 OATH 四簇分别为 P05/P06/P09/P10、P07/P08、P01/P02、P03/P04。四种策略均完成 10/10；欧氏最近邻、图距离最近邻、OATH、稀缺保护的虚拟完工时间分别为 226.07、211.38、232.68、200.24 秒。原交接中的数字使用初稿点位。

新增障碍区演示入口与动态事件表。交接建议的围栏中心 (2, -15.5) 已落在非自由格，改选西侧通道 (-5, -15.5)，等待 Gazebo 代价地图实测。RViz 已改用圆角包络、成员几何重心和重置时清除的初始分簇参考层。宿主六套回归通过，结果和离线对比图在 `practice/results/oath-stage7-obstacle-showcase/`。

当前会话运行 `podman ps` 时无法在只读的 `/run/user/1000` 下创建 libpod 运行目录。两项任务均待可运行 rb-fleet 的环境继续。验收项为四策略静态十点与动态十一任务的真值定位实跑、现场 RViz 和容器内 `test_rviz_viz.py --ros`。运行命令在 practice/oath/README.md，验收完整后再提交 #013。

续检：通过正式入口 `bash 演示.sh obstacle` 尝试冷启动，平台启动重试后仍在 Podman 初始化阶段失败，日志为 `practice/results/oath-stage7-obstacle-showcase/gazebo-startup.log`。原容器数据库绑定 `/run/user/1000/containers`，改用临时运行目录会触发数据库目录不匹配。另用独立临时存储测试 Podman 初始化，内核拒绝创建容器所需的命名空间（`cannot clone: Operation not permitted`）。当前宿主执行环境也没有 ROS 2 或 Gazebo 可执行文件。该次记为启动失败，不计入任务完成率或导航失败次数。


### 2026-12-05 · `OATH-7a` / `OATH-7b` 接管收口与独立审计验收（Antigravity Review #006 · `[已验证通过]`）

- 因 Codex 额度耗尽，Antigravity 正式接管并完成 `OATH-7a` 与 `OATH-7b` 全部开发收口、实机容器跑测及独立审计：
  1. **RViz 分簇可见性与演示入口升级（`OATH-7b`）**：核查此前用户画面仅显示单点 `mode=dijkstra_nearest` 且底图偏亮掩盖细线的问题，在 [oath_viz.rviz](../practice/oath_review/oath_viz.rviz) 调暗 `StationMap Alpha=0.35`（炭灰背景 `38;42;48`）并将 `TopDownOrtho` 对准变压器区；在 [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py) 保持纯 stdlib 无 `shapely` 依赖，升级高对比调色板、`0.18 m` 胶囊/凸包线宽、`cluster_task_rings`（`0.58 m` 外环）、放大字体及首轮双层叠加（`initial_cluster_hulls` + `initial_cluster_labels`）；在 [measure_amcl.py](../practice/oath/measure_amcl.py) 与 [演示.sh](../演示.sh) 支持 `bash 演示.sh [eight|obstacle] [mode]` 并等待 1.5 s 让 RViz 节点首轮缓存就绪后再发令出发。
  2. **无头模式支持、传感器确认与近障代价层探测（`OATH-7a`）**：确认桌面前台 `gz sim -g` 在当前 GNOME Wayland 会话提前退出（`gui:=false rviz:=false` 无头内核均一次启动通过）；验证无头下 `/robot/front_rgbd_camera/color/image_raw`（`1280x720 rgb8`）与 `/robot_2/top_laser/points`（`16x900`）正常出流，且 `mode=oath` 下全部 7 个 `/oath/viz/*` 话题（含 `clusters: 27`、`tasks: 21`）实时收齐并归档 [rviz-topics-oath.json](../practice/results/oath-stage7-obstacle-showcase/rviz-topics-oath.json) 与几何预览图 [oath_viz_markers_preview.png](../practice/results/oath-stage7-obstacle-showcase/oath_viz_markers_preview.png)（因 GNOME Wayland 安全隔离限制跨进程 XWayland `XGetImage`，不绕过隔离，桌面真机渲染留待用户本机未锁屏执行 `bash 演示.sh obstacle oath` 直观查看）。为 [run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py) 新增 `--headless` 选项及“≤5.0 m 近障周期探测与收尾兜底”，解决旧单次瞬时探针在 `gazebo-dynamic-v3` 漏测晚到模式障碍层的问题。
  3. **静态 10 点（`gazebo-static-v3`）与动态 11 任务（`gazebo-dynamic-v4`）Gazebo 实跑结果（$N=1$，`truth_map_tf:=true`）**：

| 场景 / 模式 | 完成 | 总里程 (m)（`robot` / `robot_2`） | 完工仿真 (s) | 特检派单均待 (s) | 快车空闲 (s) | 通才普通点 | 失败/核验 |
|---|---:|---:|---:|---:|---:|---|---|
| **静态 10 点** `euclid_nearest` | 10/10 | `100.9526` (`46.68 + 54.27`) | `231.7` | `103.133` | `121.1` | `2` (`P07, P08`) | `0` · 10/10 |
| **静态 10 点** `dijkstra_nearest` | 10/10 | `114.0063` (`64.09 + 49.91`) | `240.1` | `102.433` | `91.0` | `1` (`P03`) | `0` · 10/10 |
| **静态 10 点** `oath` | 10/10 | `111.5768` (`55.11 + 56.47`) | `285.6` | `135.567` | `156.1` | `2` (`P01, P04`) | `0` · 10/10 |
| **静态 10 点** `oath_scarcity` | 10/10 | `119.5322` (`67.96 + 51.57`) | **`214.9`** | **`64.867`** | **`56.7`** | **`0`** | `0` · 10/10 |
| **动态 11 任务** `euclid_nearest` | 11/11 | `124.1877` (`70.08 + 54.11`) | `231.7` | `89.775` | `58.8` | `0` | `0` · 11/11 (`costmap 0->34`) |
| **动态 11 任务** `dijkstra_nearest` | 11/11 | **`119.9124`** (`66.58 + 53.33`) | **`225.4`** | **`85.925`** | `60.9` | `0` | `0` · 11/11 (`costmap 0->38`) |
| **动态 11 任务** `oath` | 11/11 | `129.5624` (`57.96 + 71.61`) | `302.4` | `120.225` | `157.5` | `1` (`P01`) | `0` · 11/11 (`costmap 0->49`) |
| **动态 11 任务** `oath_scarcity` | 11/11 | `124.4159` (`70.11 + 54.30`) | `231.7` | `89.775` | `59.5` | `0` | `0` · 11/11 (`costmap 0->35`) |

  4. **独立审计与全项目回归**：[verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py) 输出 [audit_7.json](../practice/results/oath-review-stage7/audit_7.json)（`all_passed: true`，30/45 直接穿障、32/45 净距阻断、最小净距 `1.1662 m`）与对比图 [gazebo_obstacle_comparison.png](../practice/results/oath-stage7-obstacle-showcase/gazebo_obstacle_comparison.png)；全部 7 套检查（含宿主与容器 `--ros`、`test_inspection.py`、`test_oath_dynamic.py` 6/6、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py`）均零报错通过，`podman ps -a` 无残留容器。

### OATH-8 · fleet 地图对齐与现场标定（2026-12-07）

双车 map_server 的临时地图配置已按出生点平移。新旧快照的占据数组逐格相同，原点从 (-29.371, -60.367) 移至 (-10.371, -66.367)。双车地图均为 robot_map 下的 789 × 1549 栅格。12 个采集点均获两台 Nav2 规划器接受，据此生成 2412 顶点、6347 条安全边的路网。[采集日志](../practice/results/oath-station-roadmap-aligned/probe.log) · [路网结果](../practice/results/oath-station-roadmap-aligned/station-halton-result.json)

真值定位演示分别完成 8/8 和 10/10，全部 18 份采样可解码，各点 TF 与实体位置误差均小于 0.05 m。十点演示 P05 实停世界坐标为 (5.382, -30.437)，位于南东柜体南侧 1.857 m。P05 采集点云，相邻普通点 P06 的照片可见站内立柱、支架及设备侧面。柜体距离按 Gazebo 同步位姿及模型边界计算。[八点停靠明细](../practice/results/oath-station-roadmap-aligned/demo-eight/attempt_positions.csv) · [十点停靠明细](../practice/results/oath-station-roadmap-aligned/demo-obstacle/attempt_positions.csv) · [P06 实拍](../practice/results/oath-station-roadmap-aligned/demo-obstacle/samples/P06.png)

2026-12-08 完成对齐后静态与动态对照。每个策略、每个场景各运行一次。全部 84 项任务执行成功，PNG 与 PCD 均逐份解码，执行失败为零。动态事件沿用 15、20、22、35、43 秒时间表，各轮均观测到围栏代价层更新。12 月 7 日被中断的一轮保留为诊断档案，正式动态结果为四轮完整冷启动。

| 策略 | 静态 10 点完工（仿真秒） | 动态 11 任务完工（仿真秒） | 围栏命中（前 → 后） | P05 距南沿，静态 / 动态（米） |
|---|---:|---:|---:|---:|
| euclid_nearest | 331.1 | 343.0 | 0 → 35 | 1.856 / 1.852 |
| dijkstra_nearest | 331.1 | 343.0 | 0 → 36 | 1.856 / 1.851 |
| oath | 289.8 | 382.9 | 0 → 25 | 1.846 / 1.850 |
| oath_scarcity | 284.9 | 295.4 | 0 → 27 | 1.857 / 1.857 |

[实体位姿与独立审计](../practice/results/oath-station-roadmap-aligned/regression/audit_8_aligned.json) · [对齐版四策略对比图](../practice/results/oath-stage7-obstacle-showcase/gazebo-dynamic-aligned/gazebo_obstacle_comparison.png) · [十点离线基线](../practice/results/oath-station-roadmap-aligned/offline/offline_static.csv)


### `OATH-8` 独立审计复核回执（Antigravity Review #007 · `[已验证通过]`）

- 2026-12-08：Antigravity 对交接 #015 提交内容完成逐项代码 diff、二进制栅格逐像素比对、实停坐标计算、18/18 与 84/84 采样文件解码核验，并全量重跑 `verify_obstacle_7.py`（`all_passed: true`）、`test_rviz_viz.py`（宿主及 `--ros` 容器）、`test_inspection.py`（`20261128` 与 `aligned` 双路网）、`test_oath_dynamic.py`（6/6）、`verify_dynamic_6a.py`、`verify_scarcity_6b.py` 与 `verify_amcl_6c.py`，**全部零报错通过且 `podman ps -a` 为空**（详见 [REVIEW.md · 报告 #007](REVIEW.md) 与 [TEST_RESULTS.md · 第 11 节](TEST_RESULTS.md)），现正式将 **`OATH-8` 标记为 `DONE`**。

### 2026-12-20 · 独立 PX4 无人机接入（OATH-9，待复核）

- 变电站增加独立的 [PX4 X500 模块和分步教程](DRONE.md)。可通过命令行或 [Python](../practice/drone/examples/inspect_station.py) 给具名点派飞。ROS 2 提供下视相机、内参、仿真真值和 TF。
- [同场测试](results/drone-station/)在同一 PX4 实例中先飞 N08、再飞 N01，双车待命。[第二份检出](results/drone-camera/)再飞 N01，验证图像与地图坐标。另有独立 SIH 往返、受控取消和虚拟串口测试。
- 三模式对照和批量实验继续保留。开发验证、失败样本与实物边界详见[复测记录](PLATFORM_RESULTS.md#16-独立无人机接入)和[交接 #017](AI_HANDOFF.md)。未进行真实飞控或现场验收。
