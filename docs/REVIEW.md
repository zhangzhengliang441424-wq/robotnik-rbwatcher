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

---

## 2026-11-28 · Antigravity 独立代码审查与复核报告 #003（`OATH-6a` 动态 Gazebo 三模式对照：`1126927` / `39f73f4`）

- **审查人**：Antigravity（独立审查与测试工程师）
- **审查对象**：Codex 提交 [1126927](../practice/oath/run_gazebo_dynamic.py) 与 [39f73f4](PROGRESS.md)（`run_gazebo_dynamic.py`、`dynamic-events.json` 及三组实机证据）
- **独立复核工具**：[verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py)、[analyze_live_run.py](../practice/oath_review/analyze_live_run.py)、[summarize_gazebo_bench.py](../practice/oath_review/summarize_gazebo_bench.py)；落盘报告：`practice/results/oath-review-stage6a/audit_6a.json`
- **总体审查结论**：**`PASS`（受控事件时序、物理障碍成本层、异构能力约束、令牌终态与 8 项实验指标全部独立复核通过；标注 2 项非阻塞 P2 方法学注记后准予关闭 `OATH-6a` 并转入 `OATH-6b`）**

### 一、针对 Codex 提请核验项目的逐条独立审计结论

1. **原始产物、汇总 CSV 与动态事件核验 JSON 一致性 `[已验证通过]`**：
   - `verify_dynamic_6a.py` 基于三组原始 `events.jsonl`、`trajectory.csv`、`status.json` 独立调用 `summarize_mode()` 复算全部 8 项指标，对比 [gazebo_dynamic_benchmark.csv](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_benchmark.csv) 共有字段均达成 **`csv_mismatches: {}`**，与 [verified-dynamic-events.json](../practice/results/oath-stage6a-dynamic-20261128/verified-dynamic-events.json) 亦完全匹配。
   - 三组均完成 **9/9（100%）**，**执行失败 = 0**，**阻塞 = 0**，轨迹积分交叉核验最大误差 **`0.0 m`**，且 `9/9`（每组 **6 个 `.png` + 3 个 `.pcd`**）实盘文件均存在且非空（`all_evidence_verified: true`）。
   - 同时在当前工作区重跑 [test_inspection.py](../practice/oath/test_inspection.py) 与 [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)，**Case 1–6 全数 `PASS`**，确认零回归。
2. **仿真时钟请求与确认延迟及跨模式可控性 `[已验证通过]`**：
   - 从 Round 1 起算，三模式对 5 条外部事件的 `requested_at` 完全重合（`req_skew_s == 0.0`：`inject_obstacle=15.4 s`、`add_task=20.3 s`、`set_priority=22.4 s`、`offline=35.0 s`、`online=43.4 s`）。
   - 确认延迟 `ack_latency_s` 为 `0.70–1.64 s`；跨模式 `acknowledged_at` 最大偏差 `ack_skew_s`：`inject_obstacle` 为 `0.94 s`（`16.10–17.04 s`）、`add_task` 为 `0.70 s`（`21.00–21.70 s`）、`set_priority`/`offline`/`online` 均为 **`0.00 s`**（分别精准落在 `23.10 s / 35.70 s / 44.10 s`），受控公平性成立。
3. **Nav2 障碍层更新、路网绕行幅度及 `oath` 组 `robot=0` 物理解释 `[已验证通过]`**：
   - 注入前 `costmap-before.json` 在三组均录得 `{robot: 0, robot_2: 0}`；注入后 `costmap-after.json` 分别为 `euclid_nearest {robot: 37, robot_2: 38}`、`dijkstra_nearest {robot: 28, robot_2: 48}`、`oath {robot: 0, robot_2: 40}`。
   - 结合 `trajectory.csv` 在 `rel_sim_s ≈ 46.2 s` 抓包位姿确认：`euclid_nearest` / `dijkstra_nearest` 的 `robot` 当时位于西北通廊（`(-2.728, -0.219)` / `(-1.458, 0.250)`，距 `(-2.0, -1.5)` 仅 `1.474 m` / `1.832 m`）直接扫描到路障；而 `oath` 组此时已完成东南点位正停留在南侧 `(-3.027, -6.089)`（距路障 `4.702 m`）尚未向北穿越该区域，同组 `robot_2` 在 `(0.703, -1.916)`（距 `2.735 m`）检测到 `40` 个致命代价单元（`254`），充分证实物理与局部代价地图双端生效。
   - 离线以 11 个命名点（2 初始位姿 + `station-eight.csv` 8 点 + `D01`）重算 `StationRoadmap` 55 对 Dijkstra 距离，插入 `box(-2.3, -1.8, -1.7, -1.2)` 后共 **9/55 对**（其中 36 对任务点对中有 7 对）距离实质上升、0 对断连，最大绕行增量为 `P07 <-> P08` **`+1.3209 m`**（`7.8360 -> 9.1569 m`）。
4. **异构能力隔离与令牌终态门控 `[已验证通过]`**：
   - 三组 `succeeded_count == unique_succeeded_count == 9`，无重复执行；全部 `kind=2`（`P06`、`D01`、`P03`）均仅由具备 `[1, 1]` 能力的 `robot_2` 完成并保存非空 `.pcd`，其中 `D01` 从 `added` 到派单均为 `6.3 s`。
   - 对每项被中断重派的任务（三组均为 `robot` 在 `rel=37.1 s` 被 `offline` 中断的 `P02`），旧 `token` 均先记录 `interrupted` 终态后才在后续 `online` 恢复后重派新 `token`（`token_order_violations: []`）。

### 二、非阻塞 P2 注记与科研启示（转入 `OATH-6b`）

- **【`R11` · P2 实验机制注记】8.4 s 短掉线窗口覆盖了“中断安全释放与恢复重接”，实机跨车接管待补长窗口样本**：三组 `offline` 至 `online`（`35.7–44.1 s`）期间，`robot_2` 正处于执行 `D01`（`rel=28.0–56.0 s`）忙碌窗口，故 `robot` 恢复后即重新接管 `P02`（`interrupt_reassignments=1, peer_reassignments=0`）。`peer_reassignments > 0` 已在离散仿真回归 `test_oath_dynamic.py`（Case 6c）验证，若论文实机章节需展示跨车接管实例，可在后续消融中添加一例长时掉线或空闲车跨车接管场景。
- **【`R12` · P2 脚本与统计边界】`COSTMAP_PROBE`  stdout 末行假设 & 单次试次统计**：
  1. [run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py#L72) 直接取 `query.stdout.splitlines()[-1]` 解析 JSON，若容器内 ROS 节点偶发末尾 warning 易引发解析失败，建议改为逆序检索以 `{` 开头的可解析 JSON 行；
  2. 当前三组为 $N=1$ 单次运行，已在 `PROGRESS.md`/`README.md` 如实注明作用域；
  3. **对 `R9` 的再印证与 `OATH-6b` 靶点**：`oath` 在动态复合场景之所以以 **`96.6 s / 46.48 m`** 显著击败 `euclid_nearest`（`116.2 s / 52.79 m`）和 `dijkstra_nearest`（`133.0 s / 60.80 m`），主因是聚类先行集中清理东南区域、减少折返总程。但序列同时显示 **`robot_2` 仍顺手承接了 `P07`、`P08` 两项 `kind=1` 普通任务**，导致快车 `robot`（`0.50 m/s`）于 `70.0 s` 早早停工并**空闲等待 `27.3 s`**，且将特殊任务平均派单等待拉长至 `28.467 s`（高于 `euclid_nearest` 的 `23.800 s`）——该真实数据为下一阶段 **`OATH-6b`（稀缺感知 / 类型分离 OATH 消融）** 提供了清晰的优化空间。

## 2026-11-28 · OATH-6b 提请独立复核

请审查 `806d224` 的混合簇基线隔离、按连通分量和类型分组、稀缺供给判定及退出条件。离线 12 点和两组 Gazebo 实跑已完成。建议复算新加入 D01 时二号车占用及原有优先级变化，确认动态平均派单加快与突发高优先级任务等待增加两项均成立。 [运行结果与回归证据](../practice/results/oath-stage6b-20261128/)

---

## 2026-11-28 · Antigravity 独立代码审查与复核报告 #004（`OATH-6b` 稀缺能力感知消融：`806d224` / `dabe741`）

- **审查人**：Antigravity（独立审查与测试工程师）
- **审查对象**：Codex 提交 [806d224](../practice/oath/inspection.py) 与 [dabe741](../practice/oath/benchmark_scarcity.py)（`inspection.py`、`live.py`、`run_gazebo_dynamic.py`、`test_inspection.py`、`benchmark_scarcity.py` 及三组四模式证据）
- **独立复核工具**：[verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) + [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py)；落盘报告：`practice/results/oath-review-stage6b/audit_6b.json`
- **总体审查结论**：**`PASS`（原论文 `oath` 忠实基线零扰动、稀缺判定与退避逻辑正确、离线与 Gazebo 静/动态全数复核通过；识别出 `R13` 慢速通才尾单锁定与非抢占突发等待两项科研机理权衡，准予关闭 `OATH-6b` 并转入 `OATH-6c`）**

### 一、针对 Codex 提请审查项目的逐条审计结论

1. **原论文混合簇基线严格隔离 `[已验证通过]`**：
   - 审阅 `d6b7734..806d224` diff 确认 [inspection.py](../practice/oath/inspection.py#L226-L283) 以 `scarcity = self.mode == 'oath_scarcity'` 隔离新增路径，`BASELINE_MODES`（`euclid_nearest`、`dijkstra_nearest`、`oath`）行为无任何逻辑改变；[verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) 离线独立复跑全部 4 模式，20 项确定性指标与 [offline_12site.csv](../practice/results/oath-stage6b-20261128/offline/offline_12site.csv) 零偏差（`euclid_nearest` 与 Stage-2 `benchmark_station.csv` 确定性指标亦精确吻合；Stage-2 后 `a03d493` 修复了 `R7`/`R8`，`d6b7734 === 806d224` 连续性由 `legacy-policy-replay.log` 与 diff 双重印证）。
2. **按连通分量和任务类型双重分离聚类 `[已验证通过]`**：
   - `cluster_and_bid()` L237–238 在 `scarcity` 开启时同时检查 `task.kind == root.kind` 与 `isfinite(distance)`，确保每个连通分量内仅对同类型（如纯 `kind=1` 或纯 `kind=2`）执行凝聚层次聚类与归一化类配比 `psi`，从结构上消除混装簇；[test_inspection.py](../practice/oath/test_inspection.py#L25-L26) 对竞标明细断言全部簇均为单类型。
3. **稀缺供给判定 `pending_skill_supply()` 与四重兜底退出条件 `[已验证通过]`**：
   - `pending_skill_supply()` L221–224 基于在线且通过 `self.eligible()` 的车辆集合动态识别独占需求 `protected[robot.id]`。当且仅当满足全部 4 条件时施加 `SCARCITY_BID_FACTOR = 4.0` 惩罚（L271–273）：1）`scarcity` 启用且存在可做候选 `choice`；2）当前竞标车持有独占待分配技能类型；3）当前簇不属于其独占类型；4）当前在线舰队中仍有其他可达该簇任务的替补供给者（`all(supply[task.id] - {robot.id} for task in choice)`）。
   - 当独占 `kind=2` 清零、或专才 `robot` 下线、或专才离散/障碍阻断不可达（`test_inspection.py` L28–64 新增全覆盖用例 + `test_oath_dynamic.py` Case 1–6 全 PASS）时，惩罚因子均瞬时归 `1.0`，不存在死锁或任务搁浅风险。
   - **顺带复核 `R12` 已修复 `[已验证修复]`**：[run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py#L67-L90) 已实现逆序校验 `parse_costmaps()` 跳过尾行非 JSON 警告，`test_inspection.py` L144–147 新增单测通过。
4. **Gazebo 静态 8 点 & 动态 9 任务全量审计 `[已验证通过]`**：
   - `verify_scarcity_6b.py` 独立复核 [gazebo_static_benchmark.csv](../practice/results/oath-stage6b-20261128/gazebo_static_benchmark.csv)（8/8 完成，0 失败，0.0 m 误差，8/8 PNG/PCD）与 [gazebo_dynamic_benchmark.csv](../practice/results/oath-stage6b-20261128/gazebo_dynamic_benchmark.csv)（9/9 完成，0 失败，0.0 m 误差，9/9 PNG/PCD），四模式 `csv_mismatches: {}`；动态 4 组外部事件 `req_skew_s == 0.0`（`15.4 / 20.3 / 22.4 / 35.0 / 43.4 s`），`ack_skew_s <= 0.94 s`，`P05` 中断重派严格在旧令牌终止后发新令牌（`token_order_violations: []`）。
   - 动态组 `oath_scarcity` 的 `costmap-after = {robot: 0, robot_2: 1}` 系因抓包时刻 `rel=46.2 s` `robot` 在东南侧 `(2.208, -4.338)`（距路障 `5.075 m`）、`robot_2` 在北廊 `(3.032, 2.731)`（距路障 `6.574 m`）仅视野边缘掠过路障，机制合理可查。
5. **动态 `D01` 占用意图与指标权衡独立复核 `[已验证成立]`**：
   - 核对 [events.jsonl](../practice/results/oath-live-20261128-181505-qYWFDe2P/events.jsonl)：`oath_scarcity` 下 `robot_2` 在 `rel=0.0 s` 接 `P06`（`12.6 s` 完工）、`12.6 s` 即无缝转入同为 `kind=2` 的远端长距点 `P03`（直到 `56.7 s` 完工）；而 `D01` 于 **`21.7 s`** 新增入池、**`23.8 s`** 升为 `high`，正值 `robot_2` 唯一可做机器人在执行不可抢占租约 `P03` 期间。因此 `robot_2` 一完工立即于 `56.7 s` 承接 `D01`（`93.1 s` 完成），独立复算结果与 [dynamic_event_comparison.json](../practice/results/oath-stage6b-20261128/dynamic_event_comparison.json) 完全吻合：**全局特殊任务平均派单等待由 `28.467 s` 显著降至 `16.100 s`（-43.4%），平均完成等待微降至 `48.300 s`；同时突发高优 `D01` 的单点派单等待由 `6.3 s` 上升至 `35.0 s`**，Codex 分析真实准确。

### 二、科研发现与下一阶段演进靶点（非阻塞）

- **【`R13` · 科研机理发现】静态 8 点“慢速通才尾单锁定（Slow-Generalist Tail Lock-In）”现象**：
  - 静态 `oath_scarcity`（`181231-8Ez8tTvG`）中，快车 `robot` 在 `72.8 s` 提前完工后空闲 `44.1 s`，总完工反较原版 `oath` 慢 `10.5 s`（`116.9 s` vs `106.4 s`）。独立审计定位根因：Round 6（`rel=56.7 s`）时 `robot_2` 刚在东北角 `P03` 收工，全图仅剩西北角 `P04` 一个 `kind=1` 任务（`pending_skill_supply` 对 `kind=2` 已清零 -> `scarcity_factor` 按规则降回 `1.0`），此时快车 `robot` 正处于执行 `P08`（`49.7–72.8 s`）途中而不可竞标，于是慢车 `robot_2` 以 `0.25 m/s` 单方面领走 `~10 m` 远的 `P04`（耗时 `60.2 s`，`116.9 s` 才收工），而若等 `16.1 s` 由快车接力预计仅需至多 `~90 s`。
  - **科研价值**：清晰揭示了双车静态/动态场景下“静态贪心去杂 vs 预计完单 ETA 协同避让（ETA-aware reservation）”在 `12 点长廊（324.38 -> 289.44 s, -10.8%；快车空闲 -49.9%）` 成立、在 `8 点紧凑回环（优先保特检 -78% 等待，尾单触发跨区域让渡)` 的边界条件，完整纳入毕业/科研论文的消融讨论节将极具深度。
- **下一步**：正式标记 `OATH-6b` 为 `DONE`，在 [AI_HANDOFF.md · 交接 #009](AI_HANDOFF.md) 激活 **`OATH-6c`（边界受限近邻吸附 `R8` 进阶、真实 AMCL 定位对照、`LTL-D*`/LLM 架构评估）**。

## 2026-11-28 · OATH-6c 提请独立复核

请复核 `9ceebd0` 的车辆起点恢复边界，以及 `0e88537` 的 AMCL 真值观测、时间对齐和里程积分。八点真实 AMCL 8/8，十二点截止 8/12。请交叉复算 16 个证据文件、四次重派与一个跨车接手，并核对 P01、P03、P06、P11 的失败日志和 P11、P12 截止状态。LTL-D* 的公开代码编译、原版复现故障及临时删边验证可单独复核。 [AMCL 原始资料和文档](../practice/results/oath-stage6c-amcl-20261128/) · [定位与算法接口](ARCHITECTURE.md)

---

## 2026-11-28 · Antigravity 独立代码审查与复核报告 #005（`OATH-6c` 起点恢复、真实 AMCL 对照与论文扩展边界：`9ceebd0` / `0e88537` / `d9e5bb9`）

- **审查人**：Antigravity（独立审查与测试工程师）
- **审查对象**：Codex 提交 [9ceebd0](../practice/oath/core.py)（受限离图起点恢复）、[0e88537](../practice/oath/measure_amcl.py)（`amcl_pose_probe.py` 与真实 AMCL 实跑）、[d9e5bb9](ARCHITECTURE.md)（文档与 `LTL-D*`/LLM 边界评估）
- **独立复核工具**：[verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py)（审计报告落盘 `practice/results/oath-review-stage6c/audit_6c.json`，`all_passed: true`）；并同期在 `HEAD` 全量重跑 `test_inspection.py`、[test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)（6/6 PASS）、[verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py) 与 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py)，**全数 PASS**。
- **总体审查结论**：**`PASS`（`OATH-6c` 验收闭环完成；准予关闭 `OATH-6c` 并对整个 OATH 变电站双车复现主线正式结题，同时在结论中如实保留 12 点 AMCL `8/12` 超时未竟边界与 `LTL-D*`/LLM 离线验证边界）**

### 一、逐项独立复核结论

1. **受限 `0.8 m` 离图起点恢复机制（[core.py](../practice/oath/core.py#L149-L172) / [station_roadmap.py](../practice/oath/station_roadmap.py#L82-L100) / [inspection.py](../practice/oath/inspection.py#L191-L214)）`[已验证通过]`**：
   - `Roadmap.recovery_start(xy, max_radius=0.8)` 与 `StationRoadmap.recovery_visible()` 仅允许在原始已知自由单元（`occupancy == 0` 的行游程几何并集 `unary_union(runs).covers(grid_line)`）且不与任何动态 `obstacles` 相交的局部短线段内，将处于静态安全膨胀边带（`0.40 m`）外溢区域的车体起点接入最近邻连通 Halton 顶点，并通过 `Roadmap.robot_distance()` 把首段接近路程计入 `cluster_and_bid()`、`nearest()` 与 `inspection_route(..., start_distance=...)` 的车体出发弧，而任务节点与任务间图边保持完整安全净距。
   - `InspectionFleet.snapshot()` 规范暴露 `graph_snapped` 与 `snap_distance_m` 字段；`verify_amcl_6c.py` 在真地图上独立抽样验证已知空闲带顶点在 `0.6925 m`（`<= 0.8 m`）处可恢复、超半径 `(99.0, 99.0)` 与占据单元严格拒绝、跨线段加障立即失效（`all_passed: true`）。
2. **真实 AMCL 定位配置与误差/里程独立复算（[amcl_pose_probe.py](../practice/oath/amcl_pose_probe.py) / [measure_amcl.py](../practice/oath/measure_amcl.py)）`[已验证通过]`**：
   - 检查 `eight/localization-config.txt` 与 `twelve/localization-config.txt`：节点列表均包含 `/robot/amcl` 与 `/robot_2/amcl`，`tf_broadcast` 均为 `True`，且**无任何真值 TF 发布节点**，确认确系真实 `truth_map_tf:=false long_routes:=true` 实机运行。
   - 独立读取原始 `localization.csv` 对齐计算 `hypot(truth_x - tf_x, truth_y - tf_y)`（公式偏差 `max_error_formula_diff_m == 0.0`），并在各自任务执行窗重算 Gazebo 真值里程与漂移统计，与 `summary.json` 及 [localization_comparison.csv](../practice/results/oath-stage6c-amcl-20261128/localization_comparison.csv) 零偏差吻合：
     - **8 点 AMCL**（`oath-live-20261128-202348-T7zP4AWM`）：`661/661` 对齐样本，`robot` P95 误差 **`0.3794 m`**（中位 `0.3343 m`、最大 `0.4316 m`），`robot_2` P95 误差 **`1.4765 m`**（中位 `0.6292 m`、最大 `1.5763 m`）；TF 里程 `48.0295 m` vs Gazebo 真实行驶 `52.2322 m`（`29.3379 + 22.8943`），`8/8` 全部完工，`0` 失败，`8/8` 存证解码非空。同时如实核对 `attempt_positions.csv`：`robot_2` 完成 `P03` 时 TF 误差 `1.0549 m`，Gazebo 物理停靠距目标 `1.2732 m`。
     - **12 点 AMCL 超时探测**（`oath-live-20261128-202641-RjEp43EX`）：`401.8 s` 墙钟超时止于 **`8/12`**（完成 `P02, P03, P04, P05, P07, P08, P09, P10`），`2009/2009` 对齐样本下长期运行定位漂移显著放大：`robot` P95 **`3.9307 m`**（最大 `4.7885 m`），`robot_2` P95 **`4.6478 m`**（最大 `5.2964 m`）；TF 里程 `322.3396 m` vs Gazebo 真实轨迹 `226.8732 m`（`142.4361 + 84.4371`）；两轮 `snapped_dispatches` 均为 `0`，已完 `8/8` 传感器证据（两轮合计 **16/16 PNG/PCD**）均完整非空且 TF 里程核验误差 `0.0 m`。
3. **12 点 AMCL 失败日志、4 次重派、1 次跨车接手与截止令牌核对 `[已验证通过]`**：
   - `verify_amcl_6c.py` 交叉核验 `twelve/events.jsonl` 与 `twelve/gazebo-nav2.log`：
     - **`P11`（跨车接手实证 `peer_reassignments == 1`）**：`robot_2` 首派 `P11` 后于日志 L916 因 `"Goal was in lethal cost"` 失败，随后改派并由 `robot` 接手执行（截止时活跃执行中）；
     - **`P06`（3 次重试终态 `failed`）**：`robot_2` 连续 3 次在日志 L1255/1263/1267/1284/1291 因 `"Goal was in lethal cost"` 中止而标为终态失败；
     - **`P03`（局部路径为空 Abort 后重试成功）**：`robot_2` 首次在 L1520 因 `[robot_2.controller_server]: Resulting plan has 0 poses in it.` 失败（Gazebo 实距 `1.4424 m`），重派后完成；
     - **`P01`**：`robot` 在 L1736 因 `"Start occupied"` 失败一次，截止时重回 `pending`；
     - **全部 6 次失败与 4 次重派**满足 `token_order_violations: []`，且截止瞬间仅余两个合法在途令牌（`robot: ['P11', '7c361055a2ec47e7a1a1980ee70f29f1']`，`robot_2: ['P12', 'bf15dbde2ff84443a4f8771afd1e985c']`），与 `evidence_audit.json` 完全一致。
4. **`LTL-D*` 与 LLM 论文扩展验证边界核查 `[已验证边界]`**：
   - 核对 [ARCHITECTURE.md](ARCHITECTURE.md#L125-L127) 及隔离容器日志：`ltl2ba` 在 Jazzy 下成功编译（`Finished <<< ltl2ba`），最小 4 顶点用例构造 Büchi 与乘积自动机并生成有序初始方案，原版 `DStar.top_key()` 在删边/升权时抛出 `ValueError: min() iterable argument is empty`，最小补丁后在 4 顶点图通过删边绕行验证（`PASS: upstream D* preserved ordered task visits after deleting a route edge`）；**尚未接入变电站真实全图运行，LLM 在线指令解析亦未接入实时 `/oath/command`**（边界划分客观严谨，绝不虚报为已整车实机集成）。

### 二、最终结项结论

- 整个 OATH 论文在 RB-Watcher 双车变电站平台的核心复现目标已全面验证达成（详见 [TEST_RESULTS.md · 第 9 节](TEST_RESULTS.md) 与 [AI_HANDOFF.md · 交接 #011](AI_HANDOFF.md)），现正式将 **`OATH-6c` 标记为 `DONE`** 并发布项目结项验收回执。


---

## 2026-12-05 · Antigravity 独立代码审查与复核报告 #006（`OATH-7a` 跨障 10/11 任务对照与 `OATH-7b` RViz 分簇可视化升级）

- **审查人与接管收口**：Antigravity（因 Codex 额度耗尽接管工程收尾并执行独立全量审计）
- **审查与验证对象**：
  - `OATH-7a` 夹具、无头控制器与独立审计：[station-obstacle-showcase.csv](../practice/oath/fixtures/station-obstacle-showcase.csv)、[obstacle-showcase-events.json](../practice/oath/fixtures/obstacle-showcase-events.json)、[run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py)、[measure_amcl.py](../practice/oath/measure_amcl.py)、[演示.sh](../演示.sh)、[verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py)
  - `OATH-7b` 可视化节点与单测：[oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py)、[oath_viz.rviz](../practice/oath_review/oath_viz.rviz)、[test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py)
- **总体审查结论**：**`PASS`（`OATH-7a` 与 `OATH-7b` 全面验收通过，`all_passed: true`，准予关闭 `OATH-7a` 与 `OATH-7b` 并释放全部文件锁）**

### 一、关键故障排查与独立审计明细

1. **真实几何与跨障复杂度复核 `[已验证通过]`**：
   - 基于真实 `occupancy.npz` 复算：`min_clearance_m = 1.1662 m`（最低点 `P06`），`45` 条点对连线中 **`30/45`（`66.7%`）** 直接穿过占据栅格、**`32/45`（`71.1%`）** 触及 `0.50 m` 安全净距阻断（超越 `>= 65%` 目标）；首轮 `oath` 产生 4 个合法簇 `[['P05','P06','P09','P10'], ['P07','P08'], ['P01','P02'], ['P03','P04']]`（零单点簇）；动态围栏 `[-5.0, -15.5]` 造成 `2` 对任务图路绕行（`+0.0815 m`，`0` 断连）。
2. **`OATH-7b` RViz 可视化“看不出分簇”根因定位与实测校验 `[已验证通过]`**：
   - 此前用户实拍画面左上角 HUD 实为 `mode=dijkstra_nearest`（无聚类概念）、`StationMap Alpha=0.7` 浅灰底图冲淡细线、且启动未等节点缓存首轮即发车。
   - 修复后在真实 `rb-fleet`（`mode=oath`）实跑探测：`VIZ_PROBE` 确认全部 7 个 `/oath/viz/*` 话题收到非空消息（`clusters: 27`、`tasks: 21`、`assignments: 5`、`roadmap: 3`、`robots: 5`、`hud: 2`、`obstacles: 1`），记录于 [rviz-topics-oath.json](../practice/results/oath-stage7-obstacle-showcase/rviz-topics-oath.json)，并生成几何预览图 [oath_viz_markers_preview.png](../practice/results/oath-stage7-obstacle-showcase/oath_viz_markers_preview.png)。宿主 GNOME Wayland 会话限制跨进程 XWayland `XGetImage` 像素读取（返回全零），未绕过系统权限隔离，实机 3D GUI 观感由用户本机未锁屏执行 `bash 演示.sh obstacle oath` 查看。
   - 宿主与 `localhost/liang-rbwatcher:jazzy-cyclone` 容器内 `--ros` CDR 往返均 PASS（纯 Python stdlib 无 `shapely` 依赖，2 点胶囊垂直宽度不超过 `1.2 m`，`initial_cluster_hulls` 在 `z=0.04` 正常生成）。
3. **静态 10 点（`gazebo-static-v3`）与动态 11 任务（`gazebo-dynamic-v4`）Gazebo 实跑审计 `[已验证通过]`**：
   - 初次静态/动态无头探查中，静态 4 模式全 `10/10` 通过；动态首轮 `gazebo-dynamic-v3` 虽然 4 模式全 `11/11` 完成，但 `verify_obstacle_7.py` 敏锐捕获到 `euclid_nearest` / `dijkstra_nearest` / `oath_scarcity` 在 `costmap-after.json` 为 `0`：根因是 `run_gazebo_dynamic.py` 原仅在 `t = 45 s` 瞬间查询一次持久障碍层，而只有 `oath` 在 `t < 45 s` 刚好行经 `[-5.0, -15.5]` 邻域，其余三模式在 `t = 60..173 s` 才靠近 `P08`。修复为“保持初始探针 + 任意车距障碍 `<= 5.0 m` 时每隔 `>= 4.0 s` 追加探测并取逐车最大命中 + 收尾兜底”后，重跑 `gazebo-dynamic-v4` 四模式全部录得 `costmap_before = 0`、`costmap_after = 34 / 38 / 49 / 35` 且 `11/11` 零失败。
   - **定量机制分析（$N=1$，`truth_map_tf:=true`）**：
     - 静态 10 点跨障场景：`oath_scarcity` 耗时 **`214.9 s`** 为四模式最快（较 `euclid_nearest 231.7 s` 快 `7.3%`、较 `dijkstra_nearest 240.1 s` 快 `10.5%`、较原版 `oath 285.6 s` 快 `24.8%`），消除通才错接普通单（`2 -> 0`），特检平均等待由 `135.57 s`（`oath`）/ `103.13 s`（`euclid`）降至 **`64.87 s`**，快车空闲由 `156.1 s` / `121.1 s` 压低至 **`56.7 s`**。
     - 动态 11 任务（`inject_obstacle + D01(high) + offline/online`）：跨模式命令请求偏差 `req_skew_s == 0.0 s`，`D01` 全由 `robot_2` 执行、`reassignments == 1`、`token_order_violations == []`、`44/44` 传感器证据非空、轨迹复算误差 `0.0 m`。原版 `oath` 对突发紧急点 `D01` 响应最快（分配等待 **`13.3 s`**、完成等待 **`109.9 s`** vs `euclid/scarcity 22.4 s / 142.8 s`），而 `dijkstra_nearest` 因 `robot` 下线重恢复时身处西走廊就近收尾使总完工小幅最优（`225.4 s / 119.91 m`）；`oath_scarcity` 较原版 `oath` 依然实现完工 **`-23.4%`**（`231.7 s` vs `302.4 s`）、快车空闲 **`-62.2%`**（`59.5 s` vs `157.5 s`）。
4. **全项目 7 套校验脚本复验 `[全数 PASS]`**：
   - `verify_obstacle_7.py`（`all_passed: true`）、`test_rviz_viz.py`（宿主与 `--ros`）、`test_inspection.py`、`test_oath_dynamic.py`（6/6）、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py` 全部在当前最新代码下零报错通过，`podman ps -a` 无残留容器。

---

## 2026-12-08 · Antigravity 独立代码审查与复核报告 #007（`OATH-8` 双车地图坐标系 `(+19,-6)` 对齐、实体柜体停靠校验与跨障四模式重标定）

- **审查人**：Antigravity（独立审查与测试工程师）
- **审查对象**：Codex `OATH-8` 工作区修改（[navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py)、[station-obstacle-showcase.csv](../practice/oath/fixtures/station-obstacle-showcase.csv)、[obstacle-showcase-events.json](../practice/oath/fixtures/obstacle-showcase-events.json)、[measure_amcl.py](../practice/oath/measure_amcl.py)、[oath_viz.rviz](../practice/oath_review/oath_viz.rviz)、[run_gazebo_mode.py](../practice/oath_review/run_gazebo_mode.py)、[verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py)、[robotnik.sh](../robotnik.sh)、[演示.sh](../演示.sh)、[practice/oath/README.md](../practice/oath/README.md)）
- **总体审查结论**：**`PASS`（`OATH-8` 坐标系对齐、实体柜体停靠校验、静态/动态四模式全量复验与历史基线隔离全部通过，准予关闭 `OATH-8`）**

### 一、逐项独立复核结论

1. **双车地图原点 `(+19.0, -6.0)` 对齐补丁 `[已验证通过]`**：
   - 核查 [navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) diff：`make_profile()` 保持 `if simulated_pose:`（`task8`）分支原样不动，新增 `elif path.name == "demo_map.yaml":` 对 `origin` 仅施加 `[x + 19.0, y - 6.0, yaw]` 平移。
   - 独立比对 [oath-station-roadmap-20261128/occupancy.npz](../practice/results/oath-station-roadmap-20261128/occupancy.npz) 与 [oath-station-roadmap-aligned/occupancy.npz](../practice/results/oath-station-roadmap-aligned/occupancy.npz)：原点由 `[-29.371, -60.367, 0.0]` 精确平移至 `[-10.371, -66.367, 0.0]`（偏移量 `[+19.0, -6.0, 0.0]`），栅格形状 `(1549, 789)` 与逐像素占据数组 `np.array_equal == True` 完全一致；重构 12 点 Halton 路网为 `2412` 顶点 / `6347` 安全边（[station-halton-result.json](../practice/results/oath-station-roadmap-aligned/station-halton-result.json)）。
   - `src/workshop/` 保持 0 修改，历史目录 `oath-station-roadmap-20261128`、`oath-stage2-eight`、`oath-stage6a*`、`oath-stage6b*`、`oath-stage6c*`、`gazebo-static-v3`、`gazebo-dynamic-v4`、`项目知识库.md` 与 `docs/OATH工程复核与改进建议.md` 均完整未损。
2. **实机演示、Gazebo 实体停靠与传感器取证校验 `[已验证通过]`**：
   - `demo-eight`（`8/8`）与 `demo-obstacle`（`10/10`）所有点 TF 与 Gazebo 真值误差 `tf_error_m < 1e-14 m`；`demo-obstacle` 中 `P05` 物理停靠在世界坐标 `(5.382, -30.437)`，位于南东变压器柜（`world_x ∈ [4.28, 7.28]`, `world_y ∈ [-28.58, -24.58]`）南侧 **`1.857 m`**，相邻 `P06` 实拍图可见变电站立柱与变压器柜架构（[cabinet-alignment.png](../practice/results/oath-station-roadmap-aligned/demo-obstacle/cabinet-alignment.png)）。
   - 全 8 轮对齐对照基准（`gazebo-static-aligned` + `gazebo-dynamic-aligned`）中 `P05` 物理停靠坐标均为 `world_x ∈ [5.380, 5.388], world_y ∈ [-30.437, -30.426]`（距南东柜体南沿 **`1.846–1.857 m`**），全部 `18/18` 演示样本与 `84/84` 基准采样（`.png` / `.pcd`）均通过 `check_sample()` 非空解码核验。
3. **对齐后 10 点静态与 11 任务动态四模式机制复核（$N=1$，`truth_map_tf:=true`）`[已验证通过]`**：
   - [verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py) 全新独立审计返回 `all_passed: true`：几何 `30/45 (66.7%)` 直接穿障、`32/45 (71.1%)` 净距阻断、最小净距 `1.1662 m`、首轮 `oath` 4 簇 `[['P05','P06','P09','P10'], ['P07','P08'], ['P01','P02'], ['P03','P04']]` 零单点簇、西通道围栏 `[14.0, -21.5]` 造成 `2` 对绕行（`+0.0815 m`，0 断连）。
   - **对齐后核心算法反差更加显著**：由于出生点回到真实西北车库 `(0,0)/(0,-2)`（相对设备区新增 ~`20 m` 车库走廊接近路程），贪心基线（`euclid_nearest` 与 `dijkstra_nearest`）均把西北区的 `P07`/`P08` 拆分给两车，并将东北角 `P02` 遗留给慢车 `robot_2`（`0.25 m/s`）在末尾折返向北倒跑 ~`24 m`，导致静态耗时 **`331.1 s` / `153.17 m`**、动态 **`343.0 s`**；而**原版 `oath`** 通过首轮分簇把 `[P07, P08]` 与 `[P01, P02]` 整合成组消除折返，静态 10 点直接以 **`289.8 s / 136.99 m`** 全面胜出两项贪心基线（完工提速 **`-12.5%`**、总里程缩短 **`-10.6%`**）；在此之上 **`oath_scarcity`** 进一步拿静态 **`284.9 s / 135.93 m`**（`-14.0%`，特检等待由 `173.37 s` 降至 `119.93 s`）与动态 11 任务 **`295.4 s`**（较贪心快 **`-13.9%`**、较原版 `oath` 快 **`-22.9%`**、快车空闲降至 **`67.9 s`**）。
4. **全套 8 项独立检查与容器状态 `[全数 PASS]`**：
   - 同步跑通 `verify_obstacle_7.py`（`all_passed: true`）、`test_rviz_viz.py`（宿主与 `--ros` 容器）、`test_inspection.py`（`20261128` 与 `aligned` 两套路网均 PASS）、`test_oath_dynamic.py`（`6/6 PASS`）、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py`，且 `podman ps -a` 无任何残留容器。
