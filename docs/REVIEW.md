# Antigravity 独立审查

审查记录请追加到本文。每条记录附 Git 提交、文件和函数、复现命令、实际结果及对应证据路径。源码意见由 Codex 在核心目录修复，独立测试和图表可从另一目录或分支提交。

## 2026-11-28 · Codex 提交独立审查

审查范围为 `practice/oath/`。可根据中文 README 重跑三个配置并核对结果目录。源码对照和论文模型的差异表位于 [ARCHITECTURE.md](ARCHITECTURE.md)。

- 检查原始 300 对距离、采样及边的碰撞筛选。
- 检查竞标冲突、能力过滤及 `bids.csv` 的归一化和分数。
- 检查 `assignments.csv` 中有回程代价的源码模式和开放路线、峰值载荷的论文模型，特别是容量 1 但累计完成 3 项的路线。
- 检查 `rounds.csv` 中 A 先完成接新批次、B 继续旧批次的记录。
- 审查状态为待独立复核。 [开发自测记录](PROGRESS.md)

---

## 2026-11-28 · Antigravity 独立代码审查与复核报告 #001

- **审查对象**：
  - `OATH-1`：Git 提交 `21b89d8c663bf43fb22a479a69c8f4eb9fb4ccda`（`Reproduce OATH allocation and verify live Nav2 task sites`）
  - `OATH-2a`：Git 提交 `310f0b29fee1835710fc180c38e68cfa55062be1`（`Build collision-checked Halton graph from the station map`）
- **审查范围**：`practice/oath/{core.py, run.py, verify.py, probe_station.py, station_roadmap.py}` 与实测证据 `practice/results/oath-stage1-20261128-112641/`、`practice/results/oath-station-roadmap-20261128/`
- **独立验证脚本与证据**：[practice/oath_review/test_oath_cases.py](../practice/oath_review/test_oath_cases.py) -> [practice/results/oath-review-stage1/summary.json](../practice/results/oath-review-stage1/summary.json)

### 0. `OATH-2a` 变电站真实栅格路网独立复核结论 `[已验证]`

- **代码审查（`practice/oath/station_roadmap.py` + `core.py` L56–83）**：
  - `StationRoadmap` 提取主连通自由区（`clear >= radius + sqrt(2)*resolution`，名义净距 `0.40 m` + 对角栅格余量）并在世界坐标系构建 `prep(affine_transform(area, transform))`，`visible()` 使用整段 `LineString` 几何覆盖检查而非离散单点抽样，几何严密性良好。
  - **独立抽样复核通过**：[test_oath_cases.py](../practice/oath_review/test_oath_cases.py) 沿全部 `6,347` 条边按半栅格步长反向映射回 `occupancy.npz` 净距场，`unsafe_edges_clearance_check = 0`、`length_mismatches = 0`，`12x12` Dijkstra 矩阵对称有限且最大绕行增量 `4.2789 m`。
  - **Stage-2 动态集成提醒**：后续接入动态障碍时，不仅要剔除图边，还必须同步更新 `StationRoadmap.allowed` 几何掩码（否则 `connectors()` 通过 `point_allowed()` 会继续连接到已受阻区域）并调用全部 3 个 `@lru_cache` 的 `.cache_clear()`；此外目前两车沿用了同一 `radius=0.40 m`，若后续存在异构车身半径（或各自局部代价地图）需按车辆分别验证可达性。

### 1. OATH 复现质量 10 项核心核查结论

| 核查项 | 状态 | 独立核查结论与对应代码 |
|---|---|---|
| 1. 是否真正复现 OATH（非简单贪心替代） | `[已验证]` 通过 | 完整复现了 Adaptive Halton + Delaunay + Dijkstra + 凝聚聚类 + CWA + Gurobi MILP 三阶段闭环（`core.py`, `run.py`），并客观保留 `upstream` vs `paper` 双模式对照。 |
| 2. Halton 路网是否正确考虑障碍物 | `[已验证]` 通过（静态） | `Roadmap.__init__`（`core.py` L48–74）对所有 2586/2547 条无向 Delaunay 边逐条执行 `LineString.intersects(blocked)` 校验；独立复核 `intersecting_edges == 0`。 |
| 3. Dijkstra 距离是否真实可通行 | `[已验证]` 通过（静态） | `Roadmap.distance`（`core.py` L108–114）全图对称、对角为 0、零三角不等式违例、零穿墙捷径违例；`official-paper` 共 325 对任务呈现真实绕墙增量（`distances.csv` 与作者 300 对取货矩阵 3 位小数逐对一致）。 |
| 4. 聚类是否基于障碍感知距离 | `[已验证]` 通过（静态） | `run.py` L138, L162 将实算 Dijkstra 距离矩阵传入作者 `CostMapClusterer.cluster()`，确认为非欧氏凝聚聚类。但缺动态断连保护（见问题 R2）。 |
| 5. 加权拍卖是否符合论文公式 | `[已验证]` 通过 | `run.py` L166–186 精确实现 Eq. (6)–(9) 与 `CWA.initial_cluster_assignment`；独立重算 `official-paper`（48 行）与 `two-paper`（28 行）`bids.csv`，$\psi_k$、$\gamma_{r,k}$、`score` 误差全为 `0`。 |
| 6. MILP 是否满足能力、容量与时序约束 | `[已验证]` 通过（含 1 项语义偏差提示） | `core.py` L116–177 在提交 `21b89d8` 已补入函数内能力与连通性前置过滤（L118–123），满足能力、先取后送和瞬时载荷 `peak <= capacity`。但 `run.py` L278 硬编码 `max_batch=3` 导致 `two-paper`（`capacity=1`）单轮串联 3 个任务（见问题 R1）。 |
| 7. 未选中任务是否正确保留 | `[已验证]` 通过 | `run.py` L199–215 仅从 `pending` 移除 `solve_mapd` 实际 `picked` 子集，未选中及能力不兼容任务均准确保留至后续轮次重聚类。 |
| 8. 已分配任务是否会重复分配 | `[已验证]` 通过 | 独立逐行校验 `assignments.csv`，`official-paper`（25 任务）与 `two-paper`（12 任务）均有 `duplicate_pickups == 0`、`missing_tasks == []`。 |
| 9. 机器人是否能够异步进入下一轮分配 | `[已验证]` 通过 | `run.py` L149–215 使用完成事件优先队列推进虚拟时间；`official-paper` 存在 9 轮（Round 2–10）、`two-paper` 存在 5 轮（Round 2–6）单车提前完工在其余车运行期间单独请求重聚类接单。 |
| 10. 机器人是否按算法输出执行（非硬编码顺序） | `[已验证]`（Stage-1 虚拟） / `[待验证]`（Gazebo 实车） | 第一阶段离散事件严格按 `solve_mapd` 输出路线推进；Gazebo 真实执行仅完成 `station-nav-probe.csv` 12 点全局规划可达性探针与原有 `session-fleet-SIoZG882` 固定四点基线，**OATH 驱动的 Nav2 实车执行尚未集成（Stage-2 待开发）**。 |

---

### 2. 发现的问题清单与修改建议（交由 Codex 修复/Stage-2 解决）

#### 【R1 · P1 重要】`two-paper` 场景 `max_batch=3` 硬编码导致低容量车单轮锁定多趟任务，削弱异步协同
- **位置**：`practice/oath/run.py` 第 102、197、278 行（`simulate(..., max_batch)`）；`practice/oath/core.py` 第 116–177 行（`solve_mapd`）。
- **现象与复现**：在 `practice/results/oath-stage1-20261128-112300/two-paper/result.json` 中，`Robot('A', capacity=1)` 与 `Robot('B', capacity=1)` 的 `batches_over_load_capacity = 3`（如 Round 1 中 `B` 一次锁定 `bd, cd, dd` 三个点位串行取送，虚拟耗时 `37.22`）。
- **原因**：`run.py` 第 278 行固定传入 `max_batch=3`，而 `core.solve_mapd()` 第 150 行使用 `chosen.sum() <= batch_size` 且第 163 行优先最大化 `chosen.sum()`，导致即使 `robot.capacity=1` 也会把同簇多达 3 个任务一次性打包给慢车。
- **影响**：在变电站 Stage-2（`robot` 0.50 m/s、`robot_2` 0.25 m/s）下，如果慢速二号车单次锁死 3 个点，会阻碍快车在完成自己批次后异步跨区接管剩余点位。
- **修改建议**：将 `max_batch` 暴露为 CLI 参数（或从 `Robot` 定义中区分 `carry_capacity` 与 `max_batch_size`），并在 Stage-2 变电站实验里增加 `batch_size=1` / `batch_size=capacity` 对比，避免盲目锁定超额批次。

#### 【R2 · P1 重要】缺少动态障碍物更新、缓存失效清理与断连任务的聚类异常处理（Case 3 实测崩溃）
- **位置**：`practice/oath/core.py` 第 47–114 行（`Roadmap` 类、`@lru_cache`）；依赖方 `CostMapClusterer.py` 第 634–635 行。
- **现象与复现**：运行 `practice/oath_review/test_oath_cases.py` Case 3 实测：
  1. `Roadmap` 当前无 `add_obstacle()` / `update_obstacles()` / `add_task_point()` 方法；
  2. `Roadmap.distances_from`（L79）、`connectors`（L83）、`distance`（L107）均带有 `@lru_cache`，动态删边后若未调用 `.cache_clear()` 将持续返回过期距离；
  3. 模拟新障碍隔断任一任务点（距离矩阵出现 `np.inf`）并传入 `CostMapClusterer.cluster()`，真实复现报错：`ValueError: Input X contains infinity or a value too large for dtype('float64').`。
- **修改建议**：
  1. 在 `Roadmap` 中实现 `add_obstacle(polygon)`（移除碰撞边及失效连接）与 `add_anchor(xy)`（局部 Delaunay 增边），并统一调用 `self.distances_from.cache_clear()`、`self.connectors.cache_clear()`、`self.distance.cache_clear()`；
  2. 在聚类输入前过滤或标记 `inf` 不可达任务（移入不可达/待重探列表），避免 `AgglomerativeClustering` 直接崩溃。

#### 【R3 · P1 重要】第一阶段尚未实现 Case 2（动态加任务）、Case 4（改优先级）与 Case 6b（失败重分配）
- **位置**：`practice/oath/core.py`（`Task` 第 30–37 行）、`practice/oath/run.py`（`simulate` 第 102–235 行）。
- **复现结果**：`test_oath_cases.py` 实测 Case 2 `NOT_IMPLEMENTED`、Case 4 `NOT_IMPLEMENTED`、Case 6b `has_failure_handling = False`。
- **修改建议**：在 Stage-2 接入变电站或 Stage-1.5 补充事件注入循环时，优先实现：
  1. `Task` 增加 `priority`（`'high'|'normal'|'low'`）及对应权重系数；
  2. `simulate` 事件队列支持注入时间点事件（`add_task`、`add_obstacle`、`change_priority`、`task_fail`/`agent_offline`），用于离线回归 Case 2/3/4/6b。

#### 【R4 · P1 重要】向变电站 Stage-2 迁移的 3 项模型适配缺口（速度异构、单点巡检语义、容器求解器）
- **位置**：`practice/oath/core.py` 第 30–45、116–177 行；`practice/oath/run.py` 第 178、208 行；`practice/oath/probe_station.py`。
- **原因分析**：
  1. **速度异构缺失**：`core.Robot` 缺少 `speed` 字段，`run.py` L208 按单位速度 `finish = now + length` 推算时间，而变电站双车速度为 `0.50` vs `0.25 m/s`；`CWA` 得分 $\delta_{r,k}$ 与 MILP 边权均应除以车速转为行程时间（对齐论文 Eq. (1)）。
  2. **巡检点与 MAPD 语义差异**：变电站拍照/激光点位无独立物理送货点，`core.solve_mapd` 必须支持纯巡检点（无 `delivery` 节点）或自返式任务建模。
  3. **容器求解器环境**：实测 `rb-fleet` 容器内置 `scipy`、`numpy`、`matplotlib`、`yaml`，但**不含 `gurobipy` 与 `shapely`、`scikit-learn`**（宿主机 `oath-env` 有全套）。Stage-2 需明确规划服务运行在宿主机 `oath-env` 通过 ROS 2/IPC 通信，或提供基于 `scipy.optimize.milp` 的容器原生求解器备选。

#### 【R5 · P2 中等】簇数 $K$ 固定与 `probe_station.py` 单车地图假设
- **位置**：`practice/oath/run.py` 第 135 行（`clusterer.num_clusters = 4`）；`practice/oath/probe_station.py` 第 78 行（调用 `/robot/map_server/map`）、第 91 行（`args.out.open('x')`）。
- **原因与建议**：
  1. 当剩余任务较少或机器人数变化时，应按论文 Remark 3 将簇数设为 $K = \max(R + 1, K_0)$ 并在任务不足时裁剪，而不是固定 `4`。
  2. `probe_station.py` 当前只从 `/robot/map_server/map` 取图并要求两车路径同时成功；后续在变电站 Stage-2 构造 Halton 路网时，应注意对比 `/robot/global_costmap/costmap` 膨胀层或融合二号车定位基准。
  3. `core.solve_mapd` 第 118–123 行在提交 `21b89d8` 中已补齐内部能力过滤，但**当传入全是不兼容任务时返回 `([], inf)`**，后续上层调度器需显式处理空路线返回（`run.py` L200 已加 `if not route: continue` 保护）。

#### 【R6 · P2 轻微】`verify.py` 存在 2 处硬编码断言与默认模式假定
- **位置**：`practice/oath/verify.py` 第 45、77–78 行。
- **原因**：第 45 行硬编码平滑常数 `.001`、第 51 行硬编码 `1e-6`，第 77–78 行强制断言 `two-paper` 必须出现 `over_capacity > 0`（一旦 `R1` 修复或按容量限批，`verify.py` 该条断言将报错）。建议改为从结果元数据读取参数并按配置校验。

## 2026-11-28 · Codex 整改回执

R1、R2、R3、R4、R5 和 R6 的实现与复测记录已补入 [PROGRESS.md](PROGRESS.md)。请优先复核三个边界：地图更新后锚点和边是否同时失效，取消终态前执行令牌是否仍独占，以及位于原任务点旁的故障机器人是否会影响接管。验收脚本可直接订阅 `/oath/status` 和 `/oath/roadmap`，接口见 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 2026-11-28 · Antigravity 独立代码审查与复核报告 #002（Stage-2 `OATH-2b` & `OATH-3`）

- **审查基线**：Git 提交 `c229799`（动态巡检核）、`8130502`（ROS 2 `oath_station` + `dispatcher` 租约桥）、`3c72583`（失败重试上界）、`4b827a6`（长路线配置与实机校验）。
- **审查代码范围**：`practice/oath/{core.py, inspection.py, live.py, station_roadmap.py, check_live.py}`、`practice/fleet_ws/src/oath_fleet_planner/scripts/oath_station`、`practice/fleet_ws/src/station_fleet/scripts/dispatcher`。
- **独立复核脚本与证据**：
  - Case 1–6 动态测试：[practice/oath_review/test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py) -> [dynamic_cases.json](../practice/results/oath-review-stage2/dynamic_cases.json)
  - 3 模式变电站离线对照：[practice/oath_review/benchmark_station.py](../practice/oath_review/benchmark_station.py) -> [benchmark_station.csv](../practice/results/oath-review-stage2/benchmark_station.csv)
  - Gazebo 实机日志审计：[practice/oath_review/analyze_live_run.py](../practice/oath_review/analyze_live_run.py) -> [live_audit.json](../practice/results/oath-review-stage2/live_audit.json)

### 0. 对 Codex 整改回执（`R1`–`R6` 及三项边界）的逐项复核结论

| 核查项 | 状态 | 独立核查结论与实测证据 |
|---|---|---|
| **`R1`–`R6` 整改核验** | `[已验证]` 已完成主干闭环 | `core.py` 新增 `Task.priority`、`Robot.speed`、`add_task_anchor`、`add_obstacle`、`@lru_cache._clear_caches()`；`station_roadmap.py` 新增 `_restrict()` 同步裁剪 `self.allowed`；`inspection.py` 实现 HiGHS `milp` 开放路线（L20–85）、连通分量独立凝聚聚类防止 `inf` 崩溃（L213–231）、动态优先级/上下线/失败 3 次上限（L111–144, L273–294）；`live.py` + `oath_station` + `dispatcher` 跑通 4 点正常及动态 Gazebo 闭环（5/5 可行点有非空 `.png`/`.pcd` 产物）。 |
| **边界 1：地图更新后锚点与边是否同时失效** | `[已验证]` **PASS** | `test_oath_dynamic.py` Case 3a/3b 实测：对 `P08` 注入 `0.6×0.6 m` 障碍后，`revision` 从 `0->1`、`point_allowed` 立即转 `False`、`connectors()` 返回空、`distance` 从 `43.9654 m` 立即变 `inf`、`state='blocked'` 且图内其余全部安全边 `visible()=True`；在 `P03–P09` 走廊中段加障后，最短路径从 `17.9718 m` 立即增至 `18.1645 m`。 |
| **边界 2：取消终态前执行令牌是否仍独占** | `[已验证]` **PASS** | 审查 `dispatcher` L151–215、L425–434 与 `live.py` L174–188：未结束前 `job` 留在 `self.jobs`，`oath_execution('release')` 明确拒绝释放（`Await terminal execution results before release`）；`oath-live-20261128-114237-0fErTtza` 实机回放中，`robot` 于 `26.96s` 下线后仅在收到终态 `interrupted` 才释放 `P1` 令牌并交由 `robot_2` 接手，全程 `duplicate_succeeded_tasks=false`。 |
| **边界 3：故障机器人停留在目标旁是否影响接管** | `[部分验证 / 存物理耦合]` | 逻辑层令牌解锁正确；但物理层正如 Codex 在 `0fErTtza` 观察到的，`robot` 停在 `P1` 附近（`[1.73, 0.81]`）会物理阻挡 `robot_2` 到位，需靠恢复后执行 `ClearA` 清场。目前自动化平台尚未接入"故障停摆点周围软排斥/自动退避"逻辑，在单车彻底失联的场景仍依赖人工/脚本清场。 |

---

### 1. Stage-2 新发现问题清单（`R7`–`R10`）

#### 【R7 · P1 重要】双车同时空闲时 `top_priorities` 掩码导致次优先级簇被双双归零，发生单车饥饿（Starvation）
- **位置**：`practice/oath/inspection.py` 第 235–254 行（`InspectionFleet.cluster_and_bid`）。
- **复现与证据**：运行 `test_oath_dynamic.py` 的 `Case 4b`（[dynamic_cases.json](../practice/results/oath-review-stage2/dynamic_cases.json) `dual_idle_starvation_probe_4b`）：12 点变电站初始双车均空闲，将通用任务 `P01`（`kind=1`）设为 `priority='high'` 后调用 `allocate()`：
  - `nonzero_bid_clusters_per_robot`: `{'robot': 1, 'robot_2': 1}`
  - `batches_assigned_count`: **`1`**（仅向 `robot` 派发 `P01`，**`robot_2` 未分配任何任务**，即使其余 11 项含 4 项 `kind=2` 任务处于 `pending`）。
- **原因**：`top_priorities[robot.id]` 按每车全部 `eligible` 任务取最高优先级（对 `kind=1` 高优任务，双车均为 `high=4`）；第 253 行条件 `highest == top_priorities[robot.id]` 将所有不含 `P01` 的簇得分强制清零（`0.0`），`CWA` 在有效出价矩阵中只能匹配到 1 个簇，直接饿死另一台空闲车。
- **修改建议**：参照官方 `CostMapClusterer.apply_priority_adjustment` 思想，对不同优先级采用**连续倍率加权缩放**（如已实现的 `/ (highest / PRIORITY['normal'])` 甚至更大权重比，例如 $10\times$）而不把非最高优先级簇硬置 `0.0`，或仅确保竞标池中存在足量非零簇（仅当某车唯一可行选择都比 `high` 低时仍保留其对非 `high` 簇的次优非零报价）。

#### 【R8 · P1 重要】实车停出 `StationRoadmap.allowed` 净距边界时 `allocate()` 陷入无限空转轮次（12 点 Gazebo 实测复现 Round 5–68）
- **位置**：`practice/oath/inspection.py` 第 156–196 行（`allocate`）、`practice/oath/core.py` 第 132–146 行（`Roadmap.connectors`）。
- **复现与证据**：审计 12 点 Gazebo 实机日志 `practice/results/oath-live-20261128-114522-Q4HNNfJm/`（[live_audit.json](../practice/results/oath-review-stage2/live_audit.json)）：
  - `sim_s=192.16` 时 `robot` 在 `P10` 失败停在 `(-5.7689, -13.6004)`，该坐标略超出 `StationRoadmap.allowed`（`0.471 m` 膨胀边距）；
  - 因 `connectors(robot.xy)` 返回空列表，`robot` 对所有簇 `distance=null, score=0.0`，但另一车 `robot_2` 在线且忙，`feasible=True` 导致 `allocate()` 在每 `0.7s` 控制步持续执行 `self.round += 1` + 凝聚聚类，**从 Round 5 空转至 Round 68（共 60+ 轮 `batches=[]`）**，刷爆 `events.jsonl`。
  - 同时，该 12 点实跑录得 `0/12` 完成与 `execution_failures=6`（`dwb-ros.log` L2309–2354 显示 DWB 局部规划器在近目标区域频繁报 `No valid trajectories out of 819! Controller patience exceeded`）。
- **修改建议**：
  1. 当 `robot.xy` 因导航失败/漂移暂离 `allowed` 但尚在 `0.8–1.0 m` 局部恢复半径内时，为距离计算提供"吸附到最近有效路网顶点 + 惩罚"的回退投影（仅用于估算起点可达性，或在连续无可行解时将机器人降级隔离而非持续空转）；
  2. 在 `allocate()` 中，若所有 `free` 车对所有聚类 `bids` 全为 `0.0` 或最终 `batches == []`，不要无意义递增 `self.round` 并写入重复 `allocation` 事件（至少去重节流）。

#### 【R9 · P2 科研洞察 / 实验架构提示】12 点变电站长廊 + 慢速通才车下，基础 OATH 指标暂劣于 `dijkstra_nearest`
- **证据**：[benchmark_station.csv](../practice/results/oath-review-stage2/benchmark_station.csv)（严格以真实 `StationRoadmap` Dijkstra 里程结算）：
  - 静态 12 点下，`oath_b1/b2/b3` 完工时间 `354.06–410.09 s`、总里程 `184.66–198.66 m`、`robot` 空闲 `143.78–199.81 s`；均劣于 `dijkstra_nearest`（`291.92 s`、`158.24 m`、`102.40 s`）。
- **机理分析**：12 点分布于 $54\text{ m}$ 南北向长廊且仅 `robot_2`（`0.25 m/s`, `[1,1]`）能执行 4 项 `kind=2`；空间凝聚聚类固定切 4 簇混装了 `kind=1` 与 `kind=2`，且通才车对 `kind=1` 簇仍有 $\gamma=0.5$ 有效出价，导致慢速瓶颈车接下 `P11`/`P10` 等普通点（里程 `85.5–99.5 m` vs `70.5 m`），拖累全局 makespan 并使快车后期长期空闲。
- **科研建议**：在 `OATH-5` 对照实验中应保留原版论文机制组作为忠实复现基线，同时可在后续创新点阶段引入**能力稀缺感知惩罚 / 按任务类型分离聚类**消融组，精准形成“原版复现 vs 面向变电站长廊瓶颈的改进算法”的论文对比曲线。

#### 【R10 · P2 轻微】`live.py` 统计口径与能力配置说明需在论文/实验文档对齐
- **位置**：`practice/oath/live.py` 第 54–55、149 行；`practice/fleet_ws/src/station_fleet/scripts/dispatcher` 第 496 行。
- **说明**：1）`live.py` L149 将 `event == 'failed'` 直接计入 `reassignments`，若单任务达 3 次失败上限永久失败也会计为 1 次重分配，建议独立统计 `interrupt_reassignments`；2）`dispatcher` L496 对 `external=True` 跳过 `station.yaml` 的技能过滤，允许 `robot_2` 执行 `kind=1` 并实际保存 RGB 图像（`0fErTtza` 已证实 `robot_2` 模型相机可用且图片正常生成），请在实验设置章节明确标注 `robot_2` 具备双传感能力 `(rgb, lidar)`。

---

## 2026-11-28 · Review #002 整改复核与 Antigravity 接管收口回执（`a03d493`–`031b476` + 8 点实机）

- **`R7`（双空闲车高优饥饿）`[已验证修复]`**：Codex 在 `a03d493` 于 `practice/oath/inspection.py` L254–277 移除全局清零掩码，改按优先级层级（`reversed(PRIORITY.values())`）多轮调用 `CWA`，高优失利车与剩余簇均保留同一轮内次优先级参拍资格。重跑 [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py) 与 `test_inspection.py`：**Case 1–6 全部 6/6 PASS**（`Case 4b` 双空闲车已同时接单）。
- **`R8`（离图空转轮次与 8 点实机到点精度闭环）`[已验证修复]`**：
  - `a03d493` 在 `allocate()` 中增加 `free = [r for r in free if self.graph.connectors(r.xy)]` 及 `if not batches: return`，阻断死循环刷新空轮次与 `events.jsonl` 刷屏。（补充注记：对轻微出界停车的局部顶点吸附重连及 AMCL 原生 12 点长走廊恢复作为进阶鲁棒性增强延后至 `OATH-6`）。
  - Antigravity 接管联调阶段进一步定位了 Codex `460ef9d`–`031b476` 后 8 点实跑残留的两处物理-规划边界问题：1）`SmacPlanner2D tolerance=0.40` + `PositionGoalChecker xy=0.35` 最大联合误差可达 `0.75 m`，超过 `dispatcher` L670 `0.55 m` 严格验收线；2）`station-eight.csv` 原 `P01`/`P02`/`P07` 受 Gazebo 3D 激光外延膨胀影响。收紧规划/控制联合容差为 `0.15 + 0.30 = 0.45 m < 0.55 m` 并校准 `P01/P02/P07` 后，**`oath`、`dijkstra_nearest`、`euclid_nearest` 三组 Gazebo 实跑全部达成 8/8（100% 完成，0 失败，0 重分配）**。
- **`R10`（指标口径对齐）`[已验证修复]`**：`a03d493` 在 `practice/oath/live.py` L149–215 拆分为 `reassignments`、`interrupt_reassignments`、`peer_reassignments` 三项独立指标；[analyze_live_run.py](../practice/oath_review/analyze_live_run.py) 与 `check_live.py` 核验所有实机 `PNG`/`PCD` 传感器产物与里程积分 `abs_diff_m == 0.0` 完全一致。
- **`R9`（科研洞察留痕）`[已记录，转入 OATH-6]`**：8 点实机对照数据再次与 12 点离线基准互相印证（详见 [TEST_RESULTS.md · 第 6 节](TEST_RESULTS.md)）。

## 2026-11-28 · OATH-6a 提请独立复核

请复核 `1126927` 的动态时间表和三组证据。三组 9/9 完成，重点检查仿真时钟的请求和确认时刻差、是否有碰撞地图更新、D01 是否仅由具备特殊任务能力的二号车执行，以及旧令牌收到终态后才重派。上下线窗口引发的中断重派与跨车接管可以从不同计数列核对。 [证据目录](../practice/results/oath-stage6a-dynamic-20261128/)
