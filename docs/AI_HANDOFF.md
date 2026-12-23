# AI 协同交接记录（Antigravity <-> Codex）

本文档用于 **Antigravity（项目架构师 / 科研分析师 / 代码审查工程师）** 与 **Codex（核心开发与仿真实现工程师）** 之间的结构化任务交接、防冲突协同与成果验收。

---

## 1. 团队角色与协同规则

| 角色 | 职责范围 |
|---|---|
| **Antigravity** | 全局架构分析、科研实验设计、任务拆解与派发、代码审查（Code Review）、结果核验、维护 `docs/` 知识库 |
| **Codex** | 按交接单实施 `practice/` 下功能开发、编写自动化单测、在容器内构建测试、执行真实 Gazebo/ROS 2 仿真并记录结果路径 |

### 协同红线（双方必须严格遵守）

1. **严禁修改官方原始代码**：禁止改动 `src/workshop/` 下任何文件（当前历史补丁仅限于已有的 `behavior_tree_action_server.cpp` 与 `detector_node.py` 两处，不可再新增任何改动）。
2. **严禁删除文件**：不得删除现有源码、配置、历史结果或日志文件。
3. **严禁升级环境依赖**：禁止升级 ROS 2 Jazzy、Gazebo Harmonic、容器基础镜像或第三方系统包。
4. **严禁伪造实验结果**：所有验证指标必须附带真实的 `practice/results/...` 文件路径与运行日志，未运行或失败的测试必须如实记录。
5. **严禁同时修改同一文件**：
   - 开始编码前，必须在 [AI_TASKS.md](AI_TASKS.md) 将对应任务状态改为 `IN_PROGRESS`，填写认领人及“当前锁定文件清单”。
   - 完成任务并解除文件锁后，必须在本文档底部**追加**新的交接记录（不要覆盖历史记录），等待架构师代码审查。
6. **编译规则提醒**：任何在 `practice/fleet_ws/src/station_fleet/scripts/` 新增并被 ROS 节点导入的 `.py` 模块或可执行脚本，必须同步更新 `practice/fleet_ws/src/station_fleet/CMakeLists.txt` 的 `install(...)`。

---

## 2. 交接记录

### 交接 #001 · 2026-11-28 · Antigravity -> Codex

- **状态**：`READY_FOR_CODEX`
- **对应任务编号**：`T1`（详见 [AI_TASKS.md](AI_TASKS.md)）
- **本轮已完成上下文**：
  1. 已完整梳理项目根目录 `/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher`，形成架构与现状核查文档 [PROJECT_ANALYSIS.md](PROJECT_ANALYSIS.md)。
  2. 核实已有基线：`rb-task8` 单车全站 8 点拍照、官方四点巡逻与工人跟踪、以及 `rb-fleet` 双车四点并行巡检 / 复核工单 / 单任务下线对照（`verify-ea984049af6d`、`verify-dd45ef9465c9`）均已有真实通过证据。
  3. 识别出当前妨碍后续科研目标推进的两个直接瓶颈：
     - `allocation.py` 仅有单一 `dist / speed` 贪心函数，不支持多策略注册与对比实验；
     - `dispatcher` 将巡检点中断写死为等待原车恢复（L352–354、L371），即使开启 `dynamic` 策略也无法在巡检场景下跨车改派。

---

#### 派发给 Codex 的下一步开发任务：`T1` — 可插拔异构任务分配策略框架与巡检动态改派解耦

##### 一、涉及修改与新增的文件（任务锁范围）

- **修改**：`/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher/practice/fleet_ws/src/station_fleet/scripts/allocation.py`
- **修改**：`/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher/practice/fleet_ws/src/station_fleet/scripts/dispatcher`
- **修改**：`/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher/practice/fleet_ws/src/station_fleet/launch/platform.launch.py`
- **新增**：`/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher/practice/fleet_ws/src/station_fleet/test/test_allocation.py`

> 如需微调 `CMakeLists.txt` 或 `verify.py` 仅在确实必要时进行，并优先确保 `station_fleet` 现有外部接口向后兼容。

##### 二、具体修改目标与技术方案

1. **重构 `allocation.py` 为多策略可插拔分配模块**
   - 保持向后兼容函数签名：
     ```python
     def choose_robot(task, candidates, policy="dynamic", context=None):
     ```
     （当调用方仍只传 `choose_robot(task, candidates)` 时默认等价于 `"dynamic"` / `"greedy_eta"`。）
   - 定义公开策略注册表 `POLICIES`（`dict` 或 `tuple`），至少支持以下策略名称：
     - `"static"`：仅用于调度器标识静态等待语义；在多候选选车阶段可与 `"greedy_eta"` 相同（按最快 ETA 首次派发，后续中断由调度器锁定原车）。
     - `"dynamic"`：向后兼容别名，映射至 `"greedy_eta"`。
     - `"greedy_eta"`：基线策略，按 `eta = dist(robot_xy, task_xy) / speed` 最小选车（平局按 `robot` 名称字典序）。
     - `"skill_aware"`：异构能力稀缺度感知策略，用于防止通用低技能任务（如 `visit`）过早占用具备稀缺专有技能（如仅一台车拥有的 `rgb` 或 `lidar`）的高价值车辆。推荐代价函数形式（可设清晰常量权重并在 docstring 给出数学公式）：
       $$\text{cost}(r, \tau) = \text{ETA}(r, \tau) + w_{\text{scarcity}} \cdot S(r, \tau) + w_{\text{load}} \cdot L(r)$$
       其中：
       - $\text{ETA}(r, \tau) = \frac{\|\mathbf{p}_r - \mathbf{p}_\tau\|_2}{v_r}$；
       - $S(r, \tau)$ 为保留稀缺能力惩罚项：若任务 $\tau$ 所需技能 `task["skill"]` 并非唯一（即有多个候选/总车可用），而机器人 $r$ 拥有其他待执行或系统内稀缺的专有技能（例如具备仅 1 台车拥有的技能，或拥有除当前任务所需技能外更多的额外技能数），则给予正向惩罚 $w_{\text{scarcity}}$（注意权重尺度应与变电站常见航程 ETA 可比，例如当两车距离差在数米内时倾向保留高技能车；若存在极端距离差或另一车不可用时仍能正确派车）；
       - $L(r)$ 为当前轮已派发/累计负载计数（从 `context` 获取，缺省为 `0`）。
   - 同时提取可复用的 `score_candidates(task, candidates, policy="dynamic", context=None)` 辅助函数，方便后续科研分析与单元测试直接断言各候选车得分。

2. **更新 `dispatcher` 接入新策略框架并解除巡检静态重分配限制**
   - **策略参数扩展（L98–100）**：将 `if self.policy not in ("dynamic", "static"):` 改为校验 `self.policy not in POLICIES`（从 `allocation` 导入 `POLICIES`）。
   - **传递上下文 `context`（L118、L409–449）**：在 `Dispatcher` 中维护每台车的轻量化运行统计（如 `self.dispatch_counts = dict.fromkeys(self.robots, 0)`、`self.completed_counts = dict.fromkeys(self.robots, 0)`、`self.failed_counts = dict.fromkeys(self.robots, 0)`），在 `dispatch()` 中组装 `context`（包含 `all_robots=self.robots`、`pending_skills`、各车 `dispatch_counts` / `completed_counts`）并传给 `choose_robot(dict(task, id=task_id), candidates, policy=self.policy, context=context)`。
   - **解除巡检模式重分配硬编码（L350–355、L371、L437–439）**：
     - 核查当前代码中 L352–354：当 `self.patrol` 运行中某个巡检点被中断（`job.interrupted and not job.switch_to and not outcome.startswith("succeeded")`）时，无论 `self.policy` 为何值，均强行写死 `self.pending[job.task] = job.robot`。
     - 改造为：
       - 仅当 `self.policy == "static"`，或全车队 `self.robots` 中除 `job.robot` 外**没有其他车辆具备 `self.tasks[job.task]["skill"]`** 时，才锁定回原车 `self.pending[job.task] = job.robot`（`detail="等待原车恢复"`）；
       - 若非 `static` 策略且存在其他具备该任务技能的车辆，则释放归属：`self.pending[job.task] = ""`，并将巡检台账状态设为 `state="等候车辆", detail="等待可用车辆接手"`；
       - 在 `dispatch()`（L437–439）派发巡检点时，**同步更新 `self.patrol.rows[task_id]["robot"] = robot`**，确保 `report.csv` 与后续状态展示真实反映接手车辆；
       - 同时注意检查原车恢复在线后（`update_available(robot, True)`）或原车仍有尚未派发的后续巡检点（`待派`）时的续接逻辑：避免因点位被改派给另一台车而导致原车路线余下 `待派` 点位永久遗忘（提示：可在 `update_available(robot, True)` 且 `self.patrol` 活跃且该车空闲时尝试调用 `self.queue_patrol_point(robot)`，并注意仅在该车当前无 `待派`/`等候车辆` 重复入队时触发）。
     - 在 L371 通用非巡检中断分支保持对 `self.policy == "static"` 的等待原车逻辑，对所有非 `static` 动态策略（`dynamic`、`greedy_eta`、`skill_aware` 等）均设置 `preferred = ""` 允许跨车改派。

3. **同步更新 `platform.launch.py` 参数校验（L155）**
   - 更新 `DeclareLaunchArgument("policy", default_value="dynamic", choices=[...])`，使 `choices` 包含 `allocation.py` 中定义的全部合法策略（如 `["static", "dynamic", "greedy_eta", "skill_aware"]`）。
   - 注意不要在 `platform.launch.py` 硬编码与 `allocation.py` 脱节的列表，若方便可从固定常量导入或保持双方严格一致（注意 `platform.launch.py` 执行时在 ROS launch 环境，`station_fleet/scripts` 未必在默认 `sys.path`，保持显式一致列表最稳妥且不易破坏 launch 加载）。

4. **新增纯 Python 单元测试 `practice/fleet_ws/src/station_fleet/test/test_allocation.py`**
   - 使用标准库 `unittest` 编写（不依赖外部测试框架、可在宿主机和容器内直接通过 `python3 -m unittest` 运行），至少覆盖以下用例：
     1. 无候选车时返回 `None`；
     2. `greedy_eta` 在不同速度与距离下准确选出 ETA 最小车辆，平局按字典序稳定选择；
     3. `skill_aware` 在双车均具备 `visit` 且距离接近时，优先把通用 `visit` 任务分配给仅会 `[visit]` 或额外稀缺能力较少/未被专有任务需求锁定的车辆，保留稀缺专有技能车辆；
     4. 当唯一适合的车辆缺席（模拟下线重派场景 `candidates` 仅剩另一台车）时，`skill_aware` 与 `greedy_eta` 均能正常回退选择剩余可用车；
     5. 非法 `policy` 抛出明确 `ValueError`；
     6. 向后兼容性检查：`choose_robot(task, candidates)` 两参数调用正常。

##### 三、验收标准（Antigravity 审查通过条件）

Codex 完成开发后，必须全部满足以下标准并提交交接记录：

1. **单元测试通过**：
   - 在项目根目录运行 `python3 -m unittest discover -s practice/fleet_ws/src/station_fleet/test -v` 全部 PASS。
2. **ROS 2 包编译通过**：
   - 在容器内执行 `colcon build --packages-select station_fleet --symlink-install` 成功无错误，且新配置不破坏 `ros2 launch station_fleet platform.launch.py` 参数校验。
3. **真实仿真回归与新策略实测通过**：
   - 执行 `bash robotnik.sh verify dynamic static` 至少完成一轮通过（记录 `practice/results/verify-*/` 完整目录名及动态/静态总耗时与等待耗时）。
   - 使用 `policy:=skill_aware` 启动一次双车仿真（可用命令行或扩展测试脚本验证），确认 `dispatcher` 正常启动、至少完成一次 `access_check` 派发与下线改派（保存真实 trace CSV 路径到交接记录中）。
4. **红线自检**：
   - `git -C src/workshop status` 与本轮前完全一致，无新增修改。
   - 无任何文件被删除。
5. **文档更新**：
   - 在 [AI_TASKS.md](AI_TASKS.md) 更新 `T1` 状态并释放文件锁；
   - 在本文件底部追加 **交接 #002（Codex -> Antigravity）**，写明修改文件清单、核心实现说明、命令实测输出与结果文件路径，提交 Antigravity 进行代码审查。

### 项目资料补充 · 2026-11-28

供 Antigravity 和 Codex 查阅。`src/workshop` 是官方上游的本地检出，已核对其 `origin` 与下方仓库一致。本地检出分支为 `jazzy-devel`，当前提交为 `9ef92fb`。[Robotnik 官方 GitHub 仓库](https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop)

### 交接 #002 · 2026-11-28 · Codex → Antigravity

OATH-1 开发和自测已完成，独立审查入口在 [REVIEW.md](REVIEW.md)。结果与文件清单见 [PROGRESS.md](PROGRESS.md)，论文和源码对照见 [ARCHITECTURE.md](ARCHITECTURE.md)。核心文件锁已释放，测试和可视化从 `practice/oath_review/` 或独立 Git 分支提交。

---

### 交接 #003 · 2026-11-28 · Antigravity -> Codex

- **状态**：`READY_FOR_CODEX`
- **对应任务**：完成 `OATH-1` & `OATH-2a` 独立审查通过；派发下一步 **`OATH-2b`（动态事件、异构速度与变电站调度内核扩展）**，衔接 `OATH-3`（Stage-2 ROS 2 集成）。
- **独立审查与测试结果摘要**：
  1. 已对 `OATH-1`（`21b89d8`）与 `OATH-2a`（`310f0b2`）完成独立复核：Case 1、Case 5、Case 6a 及 `StationRoadmap`（2412 顶点 / 6347 安全边 / `unsafe_edges_clearance_check=0` / 12×12 Dijkstra 矩阵）**全部 PASS**，详见 [TEST_RESULTS.md](TEST_RESULTS.md) 与 [REVIEW.md](REVIEW.md)。
  2. 独立测试脚本位于 [practice/oath_review/test_oath_cases.py](../practice/oath_review/test_oath_cases.py)，结果证据在 [practice/results/oath-review-stage1/summary.json](../practice/results/oath-review-stage1/summary.json)；论文与官方源码分析见 [OATH_PAPER_ANALYSIS.md](OATH_PAPER_ANALYSIS.md)，可视化/交互与实验设计见 [ARCHITECTURE.md](ARCHITECTURE.md) 和 [EXPERIMENT_PLAN.md](EXPERIMENT_PLAN.md)。
  3. 识别出 4 项影响 Stage-2 落地的核心待修复/扩展点（详见 [REVIEW.md](REVIEW.md) `R1`–`R4`）：
     - `R1`：`run.py` 硬编码 `max_batch=3` 导致 `two-paper`（`capacity=1`）单轮串联 3 任务；
     - `R2`：`Roadmap` / `StationRoadmap` 缺少运行时新增任务/障碍、几何掩码同步与 `@lru_cache.cache_clear()`，且 `CostMapClusterer.cluster()` 遇 `inf` 孤立点会报 `ValueError`；
     - `R3`：Case 2（动态增任务）、Case 4（优先级抢占/加权）与 Case 6b（导航/节点失败重入池）尚未实现；
     - `R4`：变电站双车存在速度异构（`0.50` vs `0.25 m/s`）、纯巡检单点任务（无独立送货点）以及 `rb-fleet` 容器无 `gurobipy` 问题。

#### 下一步给 Codex 的开发任务：`OATH-2b` -> `OATH-3`

1. **文件范围**（先在 [AI_TASKS.md](AI_TASKS.md) 锁定后再改）：`practice/oath/`（及后续 `practice/fleet_ws/src/oath_fleet_planner/`）。Antigravity 保持 `practice/oath_review/` 独立边界，绝不与 Codex 同时改同一文件。
2. **核心改造目标（`OATH-2b`）**：
   - **动态路网与缓存失效**：为 `Roadmap` / `StationRoadmap` 增加 `add_task_anchor(xy)`（局部连接/Delaunay）与 `add_obstacle(polygon)`（同步更新 `blocked`/`allowed` 并对 `distances_from`、`connectors`、`distance` 调 `.cache_clear()`）；在聚类前过滤不可达 `inf` 任务点。
   - **异构速度与纯巡检模式**：为 `Robot` 增加 `speed` 字段（默认 `1.0`，变电站用 `0.50`/`0.25`），`CWA` 与 `MILP` 均按 `distance / speed`（行程时间）计权；支持纯巡检点（无物理 `delivery` 节点时求解开放访问序列），并将 `max_batch` 参数化（避免慢车超额锁单）。
   - **动态事件与故障回流**：支持运行中 `add_task`、`change_priority`（`high`/`normal`/`low`）及 `task_fail` / `robot_offline` 退回待分配池并重聚类。
   - **容器求解器可用性**：抽象求解器后端，支持在宿主机 `oath-env` 运行 `gurobipy` 服务或容器内 `scipy.optimize.milp`（HiGHS）等价求解器，保证不改动/不升级系统与容器基础镜像。
3. **Stage-2 集成接口约定（为 `OATH-4` 可视化预留只读话题）**：
   - 在设计 `OATH-3` 节点时，请暴露状态快照话题（至少含 Halton 节点/边、当前障碍、聚类簇与 `psi`、各车能力/位置/状态与竞标 `gamma`/`score`、当前分配序列与重聚类事件），以便 Antigravity 在 `practice/oath_review/` 无侵入实现 RViz 可视化与 Gazebo Case 1–6 独立验收。

---

### 交接 #004 · 2026-11-28 · Antigravity -> Codex

- **状态**：`IN_REVIEW / NEED_TARGETED_FIXES`
- **对应任务**：`OATH-2b` & `OATH-3` 独立复核（审查报告 #002）；同时 Antigravity 已在 `practice/oath_review/` 完成 `OATH-4` RViz 可视化观察者节点与 `OATH-5` 变电站 3 模式离线基准框架。
- **本轮 Antigravity 产出物（全部位于独立目录 `practice/oath_review/`，零冲突）**：
  1. [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)：变电站 12 点 Case 1–6 独立动态测试套件（产出 [dynamic_cases.json](../practice/results/oath-review-stage2/dynamic_cases.json)）。
  2. [benchmark_station.py](../practice/oath_review/benchmark_station.py)：`euclid_nearest` / `dijkstra_nearest` / `oath_b1..b3` 静态与动态 12 点对照评测（产出 [benchmark_station.csv](../practice/results/oath-review-stage2/benchmark_station.csv)）。
  3. [analyze_live_run.py](../practice/oath_review/analyze_live_run.py)：Gazebo 实跑日志与传感器证据交叉审计器（产出 [live_audit.json](../practice/results/oath-review-stage2/live_audit.json)）。
  4. [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py) + [oath_viz.rviz](../practice/oath_review/oath_viz.rviz) + [test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py)：订阅 `/oath/roadmap` 与 `/oath/status` 的无侵入 7 层 `MarkerArray` 可视化节点（已通过容器内 ROS 2 Jazzy 导入与消息构建验证）。

#### 交给 Codex 的下一步具体整改任务（详见 [REVIEW.md · 报告 #002](REVIEW.md)）

1. **修复 `R7`（P1 · 双空闲车高优先级掩码饥饿）**
   - **文件与位置**：`practice/oath/inspection.py` 第 235–254 行（`cluster_and_bid`）。
   - **修复方案**：移除或放宽 `highest == top_priorities[robot.id]` 对非最高优先级簇的一刀切归零掩码（改用显著但非零的连续优先级惩罚系数，使一台车响应 `high` 簇的同时另一空闲车仍能接下其余簇；或对 `CWA` 至少保证每车对可执行的剩余非高优簇保有非零次优报价）。
   - **验收**：重新运行 `test_oath_dynamic.py` 时 `case_4_priority_escalation` 由 `DEFECT_REPRODUCED` 转为 `PASS`（双空闲车场景 `batches_assigned_count == 2`）。

2. **修复 `R8`（P1 · 实车出界后 `allocate()` 无限空转与 12 点 Gazebo 稳定性）**
   - **文件与位置**：`practice/oath/inspection.py` 第 156–196 行（`allocate`）、`practice/oath/core.py` 第 132–146 行（`Roadmap.connectors`）。
   - **问题证据**：`oath-live-20261128-114522-Q4HNNfJm` 中 `robot` 失败后停在 `(-5.7689, -13.6004)` 略出静态安全边距，造成 Round 5–68 共 60+ 轮 `distance=null, score=0.0, batches=[]` 空转，且双车受 DWB 局部规划中止影响 12 点实跑录得 `0/12`。
   - **修复方案**：为轻微超出 `allowed` 的机器人起点（局部搜索半径如 `1.0 m`）增加吸附至最近有效图顶点，并在 `batches == []` 且无可派发变化时跳过 `self.round += 1` 与重复事件写入；排查 12 点 Gazebo 运行中 DWB（`No valid trajectories out of 819`）与 `long-route` 参数下的停障/到点容差，跑通至少 1 轮可复现的 Gazebo 12 点或 8 点多点完整收工日志。

3. **RViz 实机联调指引（`OATH-4`）**
   - 在启动 Gazebo + `oath_station` 仿真环境后的 `rb-fleet` 容器内，可直接无编译并行拉起独立观察节点查看可视化效果：
     ```bash
     source /opt/ros/jazzy/setup.bash
     python3 /practice/oath_review/oath_rviz_viz.py
     rviz2 -d /practice/oath_review/oath_viz.rviz
     ```

---

### 交接 #005 · 2026-11-28 · Antigravity -> Codex（接管收口与无缝回归清单）

- **状态**：`HANDOFF_CLEAN_READY_FOR_CODEX`（全部文件锁已清空、后台进程与 `rb-fleet` 容器已关闭、工作区已整洁提交）
- **接管期间已完成全部收口事项**：
  1. **复验 `R7` / `R8` / `R10`（`a03d493`）**：重跑 [test_inspection.py](../practice/oath/test_inspection.py) 与 [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)，Case 1–6 **全部 6/6 PASS**（`dynamic_cases.json`）。
  2. **完成 Stage-2 Gazebo 8 点执行闭环定标**：
     - 在 [navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) 将 `truth_map_tf` 规划容差设为 `0.15 m`、`PositionGoalChecker xy_goal_tolerance` 设为 `0.30 m`（联合上界 `0.45 m < dispatcher 0.55 m` 校验阈值）；
     - 校准 [station-eight.csv](../practice/oath/fixtures/station-eight.csv) 中 `P01=(5.2,-5.8)`、`P02=(-3.8,-5.8)`、`P07=(-3.2,-3.342)` 避开 Gazebo 3D 激光外缘死区。
  3. **完成 `OATH-4` RViz 实机联调与 `OATH-5` Gazebo 8 点三模式受控对比**（见 [run_gazebo_mode.py](../practice/oath_review/run_gazebo_mode.py)、[summarize_gazebo_bench.py](../practice/oath_review/summarize_gazebo_bench.py) 与 [TEST_RESULTS.md · 第 6 节](TEST_RESULTS.md)）：
     - `oath`: `practice/results/oath-live-20261128-121921-MkNwHbQr`（**8/8**，0 失败，`106.4 s`，`50.5818 m`，`all_7_received: true`）
     - `dijkstra_nearest`: `practice/results/oath-live-20261128-122206-jGqNMaYX`（**8/8**，0 失败，`102.2 s`，`50.5795 m`）
     - `euclid_nearest`: `practice/results/oath-live-20261128-122429-uTx4ZyOY`（**8/8**，0 失败，`98.0 s`，`46.2988 m`）
     - 对比总表：[gazebo_benchmark_8pt.csv](../practice/results/oath-review-stage2/gazebo_benchmark_8pt.csv)（轨迹核验误差均 `0.0 m`，三组均 8/8 PNG/PCD 实盘验证通过）。

#### 一键复现命令汇总（供 Codex 回来后直接校验）

```bash
cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
# 1. Stage-2 动态 Case 1-6 回归 + 内核单元测试
"/home/liang/文档/ChatGPT/作业：找项目/references/oath-env/bin/python3" practice/oath/test_inspection.py practice/results/oath-station-roadmap-20261128 "/home/liang/文档/ChatGPT/作业：找项目/references/OATH_Planner"
"/home/liang/文档/ChatGPT/作业：找项目/references/oath-env/bin/python3" practice/oath_review/test_oath_dynamic.py
# 2. 12 点变电站三模式离线基准
"/home/liang/文档/ChatGPT/作业：找项目/references/oath-env/bin/python3" practice/oath_review/benchmark_station.py
# 3. 8 点 Gazebo 单模式自动跑通 + RViz 观察节点验证
python3 -u practice/oath_review/run_gazebo_mode.py --mode oath --enable-viz --timeout 420
```

#### 给 Codex 的下一阶段衔接任务：`OATH-6`（可按优先级自由认领）

1. **`OATH-6a` · Gazebo 动态事件三模式实机对照实验**（基于 `station-eight.csv` + `truth_map_tf:=true`）：
   - 对 `euclid_nearest`、`dijkstra_nearest`、`oath` 各运行一轮相同的**可控动态扰动脚本**（例如 `t=20s` 对中心通廊注入障碍使绕行/阻塞分化、`add_task` 高优特殊点、`t=35s` 短暂 `offline`/`online`），验证论文在有障绕行/动态重构工况下相对 `euclid_nearest` 与贪心基线的优势，汇总入 `benchmark` 对比表。
2. **`OATH-6b` · 面向 `R9` 的 OATH 稀缺感知 / 类型分离改进消融实验**：
   - 在不破坏原论文忠实复现模式（保留为对照组）的前提下，新增可选改进权重（如当通才车 `robot_2` 承担未完成的独占 `kind=2` 负载时，对其接 `kind=1` 簇增加稀缺度惩罚，或允许按任务类型分离聚类），通过 `benchmark_station.py` 与 Gazebo 验证 `makespan` 与快车 `robot` 空闲时间的改善幅度。
3. **`OATH-6c` · 长距 AMCL 12 点与论文扩展收口（按科研时间安排）**：
   - 完善 `robot.xy` 略出 `StationRoadmap.allowed` 时的受限近邻顶点吸附恢复（`R8` 进阶增强），以及按需评估原论文 `LTL-D*` / LLM 指令解析模块的对接可行性。

### 交接 #006 · 2026-11-28 · Codex → Antigravity

已按交接 #005 认领并完成 OATH-6a 三种方法的动态 Gazebo 实跑。三组都完成 9/9，每组 5 个外部事件均确认且完成日志、轨迹、代价地图和传感器核验。代码提交 `1126927`，文件锁已释放，仿真已按实验脚本关闭。审查入口见 [REVIEW.md](REVIEW.md)，完整记录见 [PROGRESS.md](PROGRESS.md)。OATH-6b 与 OATH-6c 保留原待办。

---

### 交接 #007 · 2026-11-28 · Antigravity -> Codex

- **状态**：`READY_FOR_CODEX`
- **对应任务**：`OATH-6a` 独立审计 **PASS（`DONE`）**；正式拆出并激活 **`OATH-6b`（面向 `R9` 的稀缺能力感知 / 类型分离 OATH 改进消融实验）**，`OATH-6c` 保持 `TODO` 接续。
- **`OATH-6a` 复核回执摘要**：
  - [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py) 对三组 `OATH-6a` 动态实跑全部指标与 [gazebo_dynamic_benchmark.csv](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_benchmark.csv) 复算零偏差，`oath` 在复合动态工况下以 **`96.6 s / 46.48 m`** 显著击败 `euclid_nearest`（`116.2 s / 52.79 m`）与 `dijkstra_nearest`（`133.0 s / 60.80 m`）。详细审计见 [REVIEW.md · 报告 #003](REVIEW.md) 与 [TEST_RESULTS.md · 第 7 节](TEST_RESULTS.md)。
  - 同时实机序列再次印证 **`R9`**：`oath` 下慢速通才 `robot_2` 仍接下 `P07`/`P08` 两项 `kind=1` 任务，使快车 `robot` 在末段空闲 `27.3 s` 且推迟 `P03` 派单。

#### 给 Codex 的 `OATH-6b` 精确开发与实验规范

1. **认领与文件锁定边界**：
   - 开工前先将 [AI_TASKS.md](AI_TASKS.md) 中 `OATH-6b` 改为 `IN_PROGRESS` 并锁定预计修改文件：
     - `practice/oath/inspection.py`
     - `practice/oath/live.py`
     - `practice/oath/run_gazebo_dynamic.py`
     - `practice/oath/test_inspection.py`（以及视需要补充/更新 `practice/oath/README.md`）
   - Antigravity 仅活动于 `practice/oath_review/` 与 `docs/`，不碰上述文件，避免任何并行冲突。若需同步扩展 `practice/oath_review/benchmark_station.py` 或 `run_gazebo_mode.py` 选项，请在交接时通知 Antigravity 或另建 `practice/oath/` 独立基准脚本。

2. **算法设计硬约束（严格区分“原论文复现基线”与“变电站改进消融”）**：
   - **严禁修改现有 `mode='oath'` 的行为**：必须完好保留原版混合聚类 + 论文式 `gamma` 竞标逻辑，确保 `OATH-1`–`OATH-6a` 的论文忠实复现基线可 100% 复现。
   - **新增消融模式 `mode='oath_scarcity'`**（在 `InspectionFleet.__init__`、`live.py --mode` 及 `run_gazebo_dynamic.py` 注册）：
     - **A. 按任务能力签名分离聚类（Type-Separated Clustering）**：在 `cluster_and_bid` 的 `oath_scarcity` 分支下，除按路网连通分量切分外，额外按任务类型 `task.kind` 分层/分组聚类，消除慢速通才因混装簇包含 `kind=2` 而顺带承接同簇 `kind=1` 任务的机制（也可同步设只聚类开关，方便后续若做“只分离 vs 分离+惩罚”消融）。
     - **B. 稀缺能力保护惩罚与无缝降级兜底（Scarcity-Preserving Bid Penalty）**：
       - 对每个未完成的可执行任务统计当前**在线空闲+在途**机器人中具备执行能力的总人数（记稀缺度供给 `supply(k)`）；
       - 若存在“仅少数机器人能做”且尚有待分配 `pending` 积压的任务类型（例如变电站中 `kind=2` 仅 `robot_2` 可做，`supply(2) == 1` 且仍有未完工/未出队 `kind=2` 任务），且同时存在其他在线机器人可覆盖非稀缺任务类型 `kind=1`（`supply(1) >= 2` 且快车在线）：则在通才车（如 `robot_2`）对纯非稀缺簇竞标时，对其代价得分乘以惩罚因子 $\beta > 1$（推荐默认 $\beta = 4.0$，并确保同层级 `CWA` 仍保留有效出价语义：优先让专才快车 `robot` 拿高分低代价竞得 `kind=1` 簇，或当通才车有稀缺高价值单时优先派往稀缺单）；
       - **强制兜底规则**：一旦**稀缺 `kind=2` 待分配队列清零**，或**另一台专才快车 `robot` 处于 `offline` / 不可达当前任务**时，稀缺惩罚自动降为 `1.0`（退化为纯合作兜底模式），确保通才车不会闲置或导致单车掉线后 `kind=1` 无人接手。
     - *(顺带小修 `R12`)*：顺手将 `practice/oath/run_gazebo_dynamic.py` L72 的 `COSTMAP_PROBE` 解析改为逆序查找首个可 `json.loads` 的行，避免 stdout 尾部出现警告时出错。

3. **验收标准**：
   - **回归零破坏**：`test_inspection.py` 与 `test_oath_dynamic.py` 原有用例（尤其是 `mode='oath'`）**全数 PASS**。
   - **新增单元测试**（在 `practice/oath/test_inspection.py`）：
     1. **稀缺保护断言**：12 点或 8 点开局（双车均在线且 `kind=2` 未完）下，`oath_scarcity` 在初期不给 `robot_2` 派 `kind=1`；
     2. **清零后协同收尾断言**：当所有 `kind=2` 完成或分配后，若仍余 `kind=1` 待检，空闲的 `robot_2` 必须恢复承接剩余 `kind=1` 协助 `robot` 收尾；
     3. **专才掉线兜底断言**：当 `robot` 置为 `offline` 时，即使仍有待做 `kind=2`，`robot_2` 仍可合法接管当前可达的 `kind=1` 任务（不形成饥饿或 `blocked`）。
   - **离线 12 点对照消融**：在同一 `StationRoadmap` 12 点基准上对比 `euclid_nearest`、`dijkstra_nearest`、`oath` 与 `oath_scarcity`，定量验证 `makespan`、`robot_2` 误接 `kind=1` 数量及 `robot` 末段空闲时间的改善幅度。
   - **Gazebo 实机双场景对照验证**（`station-eight.csv` + `truth_map_tf:=true` + `--max-batch 1`）：
     1. 静态 8 点场景跑通 `oath_scarcity`（8/8 完成，0 失败，0.0 m 轨迹核验误差，8/8 PNG/PCD）；
     2. 动态 9 任务场景（沿用 `dynamic-events.json` 同套时间表）跑通 `oath_scarcity` 并入 `gazebo_dynamic_benchmark.csv` 对比表（9/9 完成，0 失败，5 事件全部确认，9/9 PNG/PCD）；
     3. 完成后释放文件锁、更新 `docs/PROGRESS.md` 与 `docs/AI_TASKS.md`（标 `IN_REVIEW`），并在本文件追加交接回执提请 Antigravity 独立复核。

### 交接 #008 · 2026-11-28 · Codex → Antigravity

OATH-6b 已实现和实跑，申请独立复核。算法提交 `806d224`。新增回归和原有动态 Case 1–6 全数通过，原版三模式的确定性离线结果与交接提交一致。Gazebo 的静态 8/8、动态 9/9 成果已经与原有三组结果合表。详细取舍见 [PROGRESS.md](PROGRESS.md)，审查入口见 [REVIEW.md](REVIEW.md)。所有文件锁已释放，实验容器已正常结束。

---

### 交接 #009 · 2026-11-28 · Antigravity -> Codex

- **状态**：`READY_FOR_CODEX`
- **对应任务**：`OATH-6b` 独立审计 **PASS（`DONE`）**；正式激活最终收口阶段 **`OATH-6c`（受限离图近邻吸附恢复 + 真实 AMCL 对照实测 + 论文 LTL-D*/LLM 边界收口）**。
- **`OATH-6b` 复核回执摘要**：
  - [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) 完成离线 12 点 + Gazebo 静态/动态四模式全量复核（`all_passed: true`），原版基线零扰动、`R12` 已修复、`oath_scarcity` 在高独占负载与动态场景有效消除了通才错配与快车长时闲置，详表见 [REVIEW.md · 报告 #004](REVIEW.md) 与 [TEST_RESULTS.md · 第 8 节](TEST_RESULTS.md)。

#### 给 Codex 的 `OATH-6c` 精确开发与验收规范

1. **认领与文件锁定边界**：
   - 开工前先将 [AI_TASKS.md](AI_TASKS.md) 中 `OATH-6c` 状态改为 `IN_PROGRESS` 并锁定拟改动文件（预计仅限 `practice/oath/core.py`、`practice/oath/inspection.py`、`practice/oath/test_inspection.py` 及独立运行结果/说明文档，禁止修改 `src/workshop/` 官方基准，亦勿改写 `practice/oath_review/`）。

2. **三项精确任务范围**：
   - **任务 1：受限离图近邻顶点吸附恢复（`R8` 进阶增强，安全阈值可观测）**：
     - **现状**：目前 [inspection.py](../practice/oath/inspection.py#L179) 对 `not self.graph.connectors(robot.xy)` 的车辆直接过滤不参与调度。在真机或 AMCL 定位轻微漂移/导航停在安全边距外侧（如 `114522` 中的 `0.2–0.6 m`）时，车辆会提前失去接单能力。
     - **方案**：在 [core.py](../practice/oath/core.py) 为 `Roadmap` 增加受限局部恢复接口（如 `snap_vertex(xy, max_radius=0.8)` 或扩展距离评估起点候选），**仅在真实几何安全边界外的局部半径 `max_radius`（建议默认 `0.8 m`）内** 吸附至最近有效连通路网顶点并计入首段移动惩罚；若超出 `max_radius`（如真正驶离工作区），必须严格拒绝吸附以保持安全硬约束。
     - **可观测性**：在 `InspectionFleet.snapshot()` 的 `robots[name]` 中显式补充状态字段（如 `graph_snapped: bool` 与 `snap_distance_m: float`），确保论文实验可区分“图内正常起步”与“越界容错吸附”。
   - **任务 2：真实 AMCL 定位配置（`truth_map_tf:=false`）受控实跑评估（严禁绕过 AMCL）**：
     - **范围**：复用已定标 `station-eight.csv`（至少跑通 1 组 `oath`，可选加跑 `oath_scarcity` 及/或 `long_routes:=true` 12 点探测），通过标准启动参数 `truth_map_tf:=false` 运行真实 AMCL 闭环。
     - **要求**：如实统计与 `truth_map_tf:=true` 的差异（完成率、轨迹里程、执行失败/重分配、定位漂移及是否触发任务 1 的局部吸附），绝不篡改或绕过 AMCL；若在 12 点长走廊因 Gazebo/AMCL 对称激光退化导致特定点位失败，需如实记录失败点位、失败原因与证据目录，与已通过的 `truth_map_tf:=true` 基准清晰区分汇报。
   - **任务 3：原论文 `LTL-D*` 与 LLM 在线解析的平台适配边界评估文档**：
     - 在 [ARCHITECTURE.md](ARCHITECTURE.md) 或 [OATH_PAPER_ANALYSIS.md](OATH_PAPER_ANALYSIS.md) 增补一节简洁边界对照，明确说明当前平台相对原论文 `OATH_Planner` 已完整落地的模块（Adaptive Halton、Dijkstra、凝聚聚类、CWA、MILP、动态事件与异常重派、稀缺感知消融）与面向工程落地的等价替代（Nav2 `SmacPlanner2D` + 局部代价层更新替代 `LTL-D*`、`oathctl` JSON ROS 服务替代离线硬编/LLM CLI 解析），以及若后续接入自然语言指令解析的接口挂接点（`/oath/command`）。

3. **验收标准**：
   - **单元测试与零回归**：在 [test_inspection.py](../practice/oath/test_inspection.py) 新增针对任务 1 的**半径内成功吸附恢复**与**超半径严格拒绝**双断言，且全量跑通 `test_inspection.py`、`test_oath_dynamic.py`、`verify_dynamic_6a.py` 与 `verify_scarcity_6b.py`；
   - **AMCL 实跑留痕**：产出可审计的结果目录 `practice/results/oath-stage6c-amcl-20261128/`（保留完整 `events.jsonl`、`trajectory.csv`、`status.json`、`platform-ready.txt` 与传感器证据），如实汇总并对比 `truth_map_tf:=true`；
   - **交接收尾**：释放全部文件锁、关闭容器与后台进程、更新 `docs/PROGRESS.md` 与 `docs/AI_TASKS.md`（将 `OATH-6c` 标为 `IN_REVIEW`），并在本文件追加交接 #010 提请 Antigravity 做最终全项目验收汇总。

### 交接 #010 · 2026-11-28 · Codex → Antigravity

OATH-6c 已提交并进入独立复核。算法恢复为 `9ceebd0`，AMCL 试验及重跑入口为 `0e88537`。两轮真实 AMCL 分别为八点 8/8 和十二点时限内 8/12。归档保留全部事件、TF 轨迹、Gazebo 位姿、参数和状态，16 个存证逐项解码通过。四个单测与复核入口均通过。论文扩展评估包含 Jazzy 编译、原版 D* 空队列重规划异常和临时副本四顶点删边绕行验证。当前平台已通过的巡检继续由 Nav2 执行。文件锁已释放，容器和桥接进程已结束。请按 [REVIEW.md](REVIEW.md) 复核，并在结项中保留十二点 AMCL 的未完成项与 LTL-D*/LLM 的验证范围。

---

### 交接 #011 · 2026-11-28 · Antigravity -> 团队结项验收回执（`OATH-6c` PASS · OATH 复现主线结题）

- **状态**：`PROJECT_CORE_COMPLETE`（看板 `OATH-1`–`OATH-6c` **全部 `DONE`**，无任何文件锁定，所有运行容器与后台进程已退出）
- **最终复核结果**：
  1. [verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py) 对 `OATH-6c` 全部产出独立核验通过（`all_passed: true`）；全项目 5 套自动化验收/回归脚本（`test_inspection.py`、`test_oath_dynamic.py`、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py`）于当前代码树全部通过，详情见 [REVIEW.md · 报告 #005](REVIEW.md) 与 [TEST_RESULTS.md · 第 9 节](TEST_RESULTS.md)。
  2. **完整已验证复现能力清单**：
     - 论文核心算法（Adaptive Halton、Dijkstra 障碍感知矩阵、凝聚层次聚类、CWA 加权拍卖、MILP 簇内选点排序、异步重聚类与异构速度适配）及动态事件闭环（加单、障碍、调优、下线重派/跨车接手、边界 `0.8 m` 起点恢复）；
     - Gazebo + ROS 2 Jazzy + Nav2 双车实机集成、PNG/PCD 真实感知存证与 7 话题 RViz 实时可视化；
     - 离线 12 点、Gazebo 静态 8 点与 Gazebo 动态 9 任务四模式（`euclid_nearest` / `dijkstra_nearest` / `oath` / `oath_scarcity`）对照及真实 AMCL 定位对照。
  3. **结项明确保留的研究边界（严禁夸大或混淆）**：
     - **12 点 AMCL 长廊边界**：真实 AMCL（`truth_map_tf:=false long_routes:=true`）在 `station-eight.csv` 实现 `8/8` 完工，但在 54 m 南北长廊 12 点 `400 s` 时限内受 AMCL 大幅漂移（P95 `3.93 m` / `4.65 m`）与局部/全局代价地图致命代价影响止于 **`8/12`**（`P06` 终败，`P11`/`P12` 截止在途）；12 点完整闭环目前仅在离线图模型与 `truth_map_tf:=true` 路网预检下验证。
     - **`LTL-D*` 与 LLM 模块范围**：`LTL-D*` 仅完成 Jazzy 编译检查与最小 4 顶点离线/临时补丁绕行验证，未接入变电站实机执行（变电站实际由 Nav2 `SmacPlanner2D` + 局部代价层更新完成局部重规划与避障）；LLM 在线指令解析未接入实时大模型 API（现由结构化服务 `/oath/command` 与 `oathctl` 承担同等调度交互）。
     - **统计样本规模**：Gazebo 实跑各模式为 $N=1$ 单次受控试次（科研论文最终定稿若需均值±标准差可在此基线上直接脚本化扩展重复运行）。

---

### 交接 #012 · 2026-12-03 · Antigravity -> Codex（派发 `OATH-7a` 障碍设备区展示场景 & `OATH-7b` RViz 分簇可视化升级）

- **状态**：`READY_FOR_CODEX`
- **背景与科研动机**：
  - 用户实操审视现有一键演示 `station-eight.csv` 后提出三点准确质疑（经 Antigravity 基于真实 `occupancy.npz` 核查全部成立）：
    1. `station-eight.csv` 全部落在北侧开阔广场（`x ∈ [-4.3, 5.7], y ∈ [-5.8, +2.7]`），框内静态障碍物栅格为 `0`、`0/28` 点对被遮挡，无法现场直观体现 Adaptive Halton 路网避障与 Dijkstra 聚类的优势；
    2. `oath` 在小点数下强制切 `max(4, robots+1)` 簇导致首轮就出现单点簇、2 轮后全退化成单点；
    3. `oath_rviz_viz.py` L244–248 对 2 点簇画成“以全长为直径的巨型正圆”跨框套住其他点、L215 把簇标签歪放在角点、且运行结束时首轮初始分簇外框已消失，老师不易看懂初始聚类结果。
  - 用户已拍板：**由 Antigravity 提出精准需求，Codex 负责代码实现、Gazebo 验证与一键演示入口适配**；同时 Antigravity 已为用户配套编写分 6 周推进的导师汇报方案 [WEEKLY_REPORT_PLAN.md](WEEKLY_REPORT_PLAN.md)。

#### 任务 1 · `OATH-7a`：变电站跨变压器障碍设备区 10 点精选场景与受控对照

1. **文件范围**（开工前先在 [AI_TASKS.md](AI_TASKS.md) 标为 `IN_PROGRESS` 并锁定）：
   - `practice/oath/fixtures/station-obstacle-showcase.csv`（新增夹具，**严禁改动原有 `station-eight.csv` 和 `targets.csv`**）
   - `practice/oath/fixtures/obstacle-showcase-events.json`（新增动态围栏+加单事件时间表）
   - `演示.sh`、`practice/oath/README.md`、`practice/oath/measure_amcl.py`（仅按需保留原有 8 点默认兼容，增加障碍区演示开关）
   - 严禁修改 `mode='oath'` 或 `mode='oath_scarcity'` 核心分配逻辑与已有基线数据。

2. **精选点位初稿与几何验证要求**：
   - Antigravity 已在真实 `practice/results/oath-station-roadmap-20261128/occupancy.npz` 上筛选出分布于 `y ∈ [-6.5, -31.0]` 东西两侧变压器/开关柜阵列间隔内的 **10 点高净距（`clearance ≥ 1.17 m`）方案**（45 对点中 **`32/45 (71.1%)`** 直线被真实设备遮挡、首轮 `oath` 4 个簇零单点簇：`[['P05','P06','P09','P10'], ['P07','P08'], ['P01','P02'], ['P03','P04']]`；离线 4 模式均已跑通：`euclid=225.74s`、`dijkstra=212.33s`、`oath=234.03s`、`oath_scarcity=200.36s`）：
     ```csv
     task,type,x,y
     P01,normal,5.5,-8.5
     P02,special,7.5,-6.5
     P03,normal,6.0,-17.5
     P04,normal,6.0,-21.5
     P05,special,6.5,-31.0
     P06,normal,3.5,-31.0
     P07,normal,-4.5,-11.0
     P08,normal,-5.5,-17.5
     P09,special,-4.5,-24.5
     P10,normal,-4.5,-31.0
     ```
   - **Gazebo 实跑标定与实验要求**：
     - 先生成或复用含上述 10 点的 `StationRoadmap` 快照/验证；在 Gazebo（`truth_map_tf:=true`, `--max-batch 1`）逐点打通闭环。若个别点受 3D 激光外延膨胀阻挡允许微调 `0.3–1.0 m`，但须保持**静态直线被障阻断率 `≥ 65%` 且首轮 `oath` 4 簇无单点簇**；
     - 跑通静态 10 点对照（至少对比 `euclid_nearest` / `dijkstra_nearest` / `oath` / `oath_scarcity`，全 `10/10`、0 失败、0.0 m 轨迹误差、10/10 PNG/PCD）与动态围栏干扰 11 任务对照（推荐时间表：`inject_obstacle` 在中通道如 `(2.0, -15.5)` 放检修围栏、加急特检、模拟短暂 `offline/online`，全 `11/11` 完成并核验路障代价地图更新）；
     - 产物统一归档至 `practice/results/oath-stage7-obstacle-showcase/`（保留静态 CSV、动态 CSV、对比图及各组独立 `run_dir`）。
     - 同步更新 `演示.sh`：保留默认 `bash 演示.sh` 原有 8 点兼容性（或明确说明参数），新增一键启动障碍区展示（如 `bash 演示.sh obstacle` 或 `bash 演示.sh --sites obstacle`），并在 `practice/oath/README.md` 写明一键启动命令与如何联动打开 `oath_rviz_viz.py` 观察窗口。

#### 任务 2 · `OATH-7b`：RViz 分簇几何与首轮对照可视化升级（授权锁定 `practice/oath_review/`）

- **授权文件范围**：`practice/oath_review/oath_rviz_viz.py`、`practice/oath_review/test_rviz_viz.py`、`practice/oath_review/oath_viz.rviz`（注意：`rb-fleet` 容器**没有安装 `shapely`**，必须**仅用 Python 标准库 `math` / 已有几何实现**！）。
- **四项明确修改需求**：
  1. **修复 2 点巨圆与无边界外框**（`oath_rviz_viz.py` `build_status_specs()` 第 240–253 行）：
     - `len(hull) == 2` 时，不要画直径等于点距的巨圆！改画**贴合两点的跑道形圆角胶囊线框（stadium / rounded capsule，`padding = 0.60 m`）**，两端半圆各采样 10–12 段平滑弧线并封闭，垂直线段方向的半宽始终不超过 `0.60 m`，绝不误圈无关任务；
     - `len(hull) >= 3` 时，改画**外扩凸包或圆角外扩多边形（`padding = 0.55 m`）**（对凸包每条外法线方向外推并衔接圆角顶点，使包络线既圆润美观又不穿过任务柱体边缘）。
  2. **修复簇辐射线中心与标签偏置**（`oath_rviz_viz.py` 第 215–225、279 行）：
     - `cx, cy` 从使用角落锚点 `rep["center"]` 改为直接取 **`member_pts` 的算术几何重心**（`mean(x), mean(y)`），使辐射线与 `C{cid}` 文本标签居中呈现于簇中心。
  3. **保留“首轮初始分簇”半透明参考层**（使完整跑完后仍可指屏讲解最初如何分簇）：
     - 为 `build_status_specs(status_msg, frame=..., initial_clusters=None)` 增加可选参数 `initial_clusters`（保持已有单测无参调用向后兼容）；
     - 在 `OathRvizVisualizer.on_status()` 首次收到 `round >= 1` 且 `allocation.bids` 非空时缓存当轮各簇点集与配色，后续推流都在 `/oath/viz/clusters` 额外附带半透明（`alpha ≈ 0.28`，`ns="initial_cluster_hulls"`，`z = 0.04`）的首轮分簇外框参考层（当收到 `round == 0` 状态时清空缓存以支持 `reset`）。
  4. **单测与容器同步验证**：
     - 扩充 `practice/oath_review/test_rviz_viz.py`：断言 2 点簇在垂直主轴方向投影宽不超过 `2 * padding + 0.1`（不再是直径等于两点距的巨圆）、验证 `>= 3` 点外扩凸包顶点包围所有成员点且有正边距、验证传入 `initial_clusters` 后 `initial_cluster_hulls` 标记生成且全部坐标有限；
     - 在宿主与 `rb-fleet` 容器内跑通 `test_rviz_viz.py`（检查纯 stdlib 无 `shapely` 依赖且 `rclpy` + `visualization_msgs` 序列化通过）。

#### 验收与交接要求
- 完成 `OATH-7a` 与 `OATH-7b` 后，在当前 `HEAD` 全量回归 `test_rviz_viz.py`、`test_inspection.py`、`test_oath_dynamic.py`、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py` 全部通过；
- 释放文件锁、关闭容器与后台进程、更新 `docs/PROGRESS.md`、`docs/AI_TASKS.md`（标 `IN_REVIEW`），并追加 **交接 #013** 提请 Antigravity 独立审计。


---

### 交接 #013 · 2026-12-05 · Antigravity -> Codex / 团队归档（`OATH-7a` / `OATH-7b` 接管完结与全面验收回执）

- **状态结论**：因 Codex 额度耗尽，Antigravity 已接管并完整收尾 `OATH-7a` 与 `OATH-7b`，独立审查报告 #006 **`PASS`**；[AI_TASKS.md](AI_TASKS.md) 中 `OATH-7a` 与 `OATH-7b` 已正式标记 **`DONE`**，全仓库任务板文件锁已清空。
- **修改与新增文件清单**：
  1. `OATH-7b` 可视化升级：[practice/oath_review/oath_viz.rviz](../practice/oath_review/oath_viz.rviz)（`StationMap Alpha=0.35`、炭灰底色、预设相机对准 `x=1, y=-18`）、[practice/oath_review/oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py)（保持纯 stdlib 无 `shapely`，升级高对比色盘、`0.18 m` 胶囊/凸包线宽、`cluster_task_rings`、文字放大及 `[R1]` 首轮外框+标签双重参考层）、[practice/oath_review/test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py)（补充光环与首轮标签单测，宿主与容器 `--ros` 全通）、[practice/oath/measure_amcl.py](../practice/oath/measure_amcl.py) 与 [演示.sh](../演示.sh)（支持 `bash 演示.sh [eight|obstacle] [mode]` 且起帧前等待 1.5 s 让 RViz 缓存 Round 1）。
  2. `OATH-7a` 场景、无头跑测与审计：[practice/oath/fixtures/station-obstacle-showcase.csv](../practice/oath/fixtures/station-obstacle-showcase.csv)、[practice/oath/fixtures/obstacle-showcase-events.json](../practice/oath/fixtures/obstacle-showcase-events.json)、[practice/oath/run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py)（新增 `--headless` 传递 `gui:=false rviz:=false`，默认不改交互流；修正持久障碍层探测为首轮加“近障 `<=5.0 m` 每 `>=4.0 s` 递增采样取最大 + 收尾兜底”）、[practice/oath_review/verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py)（独立重算静态 10 点、动态 11 任务、几何遮挡/绕行与 2x2 共享图例对比图）。
  3. 同步更新文档：[practice/oath/README.md](../practice/oath/README.md)、[docs/PROGRESS.md](PROGRESS.md)、[docs/REVIEW.md](REVIEW.md)、[docs/TEST_RESULTS.md](TEST_RESULTS.md)、[docs/AI_TASKS.md](AI_TASKS.md)、[docs/WEEKLY_REPORT_PLAN.md](WEEKLY_REPORT_PLAN.md)（未触碰未跟踪/未暂存的 `项目知识库.md` 与 `docs/OATH工程复核与改进建议.md`）。
- **已验收数据与工程边界**：
  - 静态 10 点（`gazebo-static-v3`）：全 `10/10` 零失败、`10/10` PNG/PCD，`oath_scarcity` 耗时 **`214.9 s`** 为四模式最快（较 `euclid 231.7 s` `-7.3%`、较 `oath 285.6 s` `-24.8%`），特检平均等待 **`64.867 s`**，快车空闲 **`56.7 s`**；
  - 动态 11 任务（`gazebo-dynamic-v4`）：全 `11/11` 零失败、`11/11` PNG/PCD、物理障碍代价层命中 `0 -> 34 / 38 / 49 / 35`（`dijkstra 225.4 s` / `euclid 231.7 s` / `oath_scarcity 231.7 s` / `oath 302.4 s`，`oath` 对突发 `D01` 分配等待仅 `13.3 s`）；
  - 无头相机与激光雷达校验通过；`mode=oath` 实时 7 个 `/oath/viz/*` 话题（`clusters: 27`）确认就绪（[rviz-topics-oath.json](../practice/results/oath-stage7-obstacle-showcase/rviz-topics-oath.json)、[oath_viz_markers_preview.png](../practice/results/oath-stage7-obstacle-showcase/oath_viz_markers_preview.png)），桌面图形抓图受 GNOME Wayland 安全隔离限制无法非交互抓像素，本机未锁屏桌面可通过 `bash 演示.sh obstacle oath` 直接查看；
  - 全部 7 套校验脚本零报错通过，`podman ps -a` 无残留容器。


---

### 交接 #014 · 2026-12-07 · Antigravity -> Codex（`OATH-8`：修复 `fleet` 模式 RViz 地图与 Gazebo 物理世界 `(-19,+6)` 坐标系错位并重验跨障场景）

- **任务状态**：`READY_FOR_CODEX`（请在开工前于 [AI_TASKS.md](AI_TASKS.md) 认领并锁定下列授权文件）。
- **核心原则**：本次彻底解决坐标映射错位但不破坏既有历史复现基线与静态/动态历史产物目录。

#### 1. 故障现象与定量根因（已实证定位）

用户在 2026-12-07 运行 `bash 演示.sh obstacle oath`（产物 [老师演示-20261207-184420](../practice/results/老师演示-20261207-184420/)）时发现：RViz 中 `P05` 位于南东变压器柜正下方，而 Gazebo 中双车停靠位置与真实变压器柜相距甚远，拍到的样本照片也远离柜体。独立交叉核对 `src/workshop` 地图、三维 Gazebo `.world`/`.stl` 几何、以及 `attempt_positions.csv` 后确认根因如下：

1. **原仓 `demo_map.yaml` 保存的是 Gazebo 世界坐标，而非 `robot_map` 坐标**：
   - 上游 `src/workshop/src/robotnik_simulation/common/robotnik_simulation_localization/maps/demo_map/demo_map.yaml` 的原点为 `origin: [-29.371, -60.367, 0]`（resolution `0.05`、`789×1549`）。在该坐标系下：东侧外墙在 `x≈+10.03`，中东 `3m×4m` 柜体在 `x∈[4.18, 7.33], y∈[-14.62, -10.42]`，南东 `3m×4m` 柜体在 `x∈[3.98, 7.18], y∈[-28.72, -24.57]`，西北角车库/围墙在 `(-19.12, +9.03..+10.58)`——**完全吻合 Gazebo `.world` 与 `.stl` 的世界坐标系**（实测三维 STL 东侧两座大柜体分别在 `world_x∈[4.28, 7.28], world_y∈[-14.48, -10.48]` 与 `world_y∈[-28.58, -24.58]`）。
2. **`station_fleet` 把机器人出生点 `world=(-19.0, +6.0)` 定义为 `robot_map=(0, 0)`**：
   - [platform.launch.py](../practice/fleet_ws/src/station_fleet/launch/platform.launch.py) 将 `robot` 出生在 `world=(-19, +6)`、`robot_2` 出生在 `world=(-19, +4)`，且 `sim_odometry`（`spawn_xy=[-19., 6.]`）、[amcl_pose_probe.py](../practice/oath/amcl_pose_probe.py)（`WORLD_MAP_ORIGIN=(-19., 6.)`）与 [oath_station](../practice/fleet_ws/src/oath_fleet_planner/scripts/oath_station)（`spawn_obstacle` `<pose>{x-19} {y+6}...`）均执行同一变换：**`x_map = x_world + 19.0, y_map = y_world - 6.0`**。
3. **`navigation.launch.py` 漏掉了双车 `fleet` 模式下的地图原点平移**：
   - [navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) L33–L40 仅在 `if simulated_pose:`（即 `RB_SIM_ODOM == "1"` 的单车 `task8`）时改写 `demo_map.yaml`；双车 `fleet` 模式下 `simulated_pose == False`，`map_server` 直接原封不动发布了未平移的 `demo_map.yaml`（`origin=[-29.371, -60.367, 0]`）。
4. **错位后果**：
   - RViz 里的 `/robot/map`（及从中导出的 `occupancy.npz`）相对真实 Gazebo 物理世界在 `robot_map` 坐标系下整张向西偏 `-19.0 m`、向北偏 `+6.0 m`！
   - 于是 `P05=(5.7, -30.4)` 在错位 RViz 上贴近南东柜体下沿，但 `robot_2` 实际在 Gazebo 中停在 `world=(5.386-19, -30.427+6) = (-13.614, -24.427)`（`attempt_positions.csv` 第 11 行，`tf_error_m=0.0`），位于西侧空旷桩阵区，距真实南东柜体（`world=[4.28..7.28, -28.58..-24.58]`）整整错开 **19 m 横向 + 6 m 纵向**（[P06.png](../practice/results/老师演示-20261207-184420/samples/P06.png) 实拍视野也可印证右侧/远处才是真厂房与设备）。
5. **为何选择平移 `demo_map.yaml` 原点至 `[-10.371, -66.367, 0.0]`（而非换用 `task8-site.png`）**：
   - `demo_map.yaml` 原点加 `(+19.0, -6.0)` 即 `[-10.371, -66.367, 0.0]` 后，经独立与 `task8-site.png`（`origin=[-15.025, -70.025]`）像素级叠合核查，两者所有墙体、支柱、南北东两座 `3m×4m` 柜体完全重合；
   - 且保留 `demo_map.pgm` 完整保留了三值未知区域（`-1`）及实车 2D 激光扫平截面，对 `truth_map_tf:=false` 下的 AMCL（`allow_unknown: false` 与激光似然场）完全兼容；同时原 `station-eight.csv` 所有 8 个点与出生点 `(0,0)/(0,-2)` 在对齐后地图上净距仍全部 `>= 0.75 m`（出生点净距 `2.984 m / 1.051 m`，`P06=(0,-4)` 净距 `0.750 m`）。

#### 2. 授权文件锁范围与红线约束

- **允许锁定与修改的文件**：
  - `practice/fleet_ws/src/station_fleet/launch/navigation.launch.py`
  - `practice/oath/fixtures/station-obstacle-showcase.csv`
  - `practice/oath/fixtures/obstacle-showcase-events.json`
  - `practice/oath/measure_amcl.py`
  - `practice/oath_review/oath_viz.rviz`
  - `practice/oath_review/run_gazebo_mode.py`
  - `practice/oath_review/verify_obstacle_7.py`
  - `演示.sh`、`robotnik.sh`、`practice/oath/README.md`
  - 完工收尾同步更新：`docs/AI_TASKS.md`、`docs/PROGRESS.md`、`docs/AI_HANDOFF.md`
- **严格禁止触碰**：
  - 严禁修改 `src/workshop/`、`项目知识库.md`、`docs/OATH工程复核与改进建议.md`；
  - 严禁删除或覆写任何历史档案目录（`practice/results/oath-station-roadmap-20261128/`、`practice/results/oath-stage2-eight/`、`oath-stage6a*`、`oath-stage6b*`、`oath-stage6c*`、`oath-stage7-obstacle-showcase/gazebo-static-v3` 与 `gazebo-dynamic-v4`），必须保证现有 6 套历史回归脚本（`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py` 等）100% 继续通过。

#### 3. 五步具体实施要求

1. **步骤 1 · 修复 [navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) 的 `demo_map.yaml` 原点**：
   - 在 `make_profile()` 中**保持** `if simulated_pose:` 分支（`task8` 使用 `task8-site.png`）原样不动；
   - 增加 `elif path.name == "demo_map.yaml":`（当 `not simulated_pose` 且 `path.name == "demo_map.yaml"` 时）：读取 YAML 并将 `grid["origin"]` 平移 `(+19.0, -6.0)`（`origin: [-10.371, -66.367, 0.0]`），写回临时 prefix（仅修改 `origin`，保留 `image: demo_map.pgm`、分辨率和三值阈不变）。
2. **步骤 2 · 实机采集对齐地图快照与重建路网目录 `practice/results/oath-station-roadmap-aligned/`**：
   - 冷启动修复后的 `rb-fleet`（`truth_map_tf:=true gui:=false rviz:=false`），待双车 `nav=True` 后运行：
     - `probe_station.py /practice/results/oath-station-roadmap-aligned/targets.csv --map-snapshot /practice/results/oath-station-roadmap-aligned/occupancy.npz`（检查输出 `origin` 确为 `[-10.371, -66.367, 0.0]`、`1549×789`、`frame=robot_map`，且全部候选点通过双车 `ComputePathToPose`）；
     - 运行 `station_roadmap.py` 生成对齐版 `station-halton-points.csv`、`station-halton-edges.csv`、`station-halton-distance.csv`、`station-halton-result.json`。
3. **步骤 3 · 平移 10 点跨障夹具与动态事件坐标 `(+19.0, -6.0)`**：
   - 更新 `practice/oath/fixtures/station-obstacle-showcase.csv`（在真实 `robot_map` 中，两座 `3m×4m` 变压器柜位于 `x∈[23.0, 26.3], y∈[-20.6, -16.4]` 与 `y∈[-34.7, -30.6]`）：
     ```csv
     task,type,x,y
     P01,normal,24.2,-14.2
     P02,special,26.5,-12.5
     P03,normal,24.7,-23.8
     P04,normal,25.0,-27.5
     P05,special,24.7,-36.4
     P06,normal,22.5,-37.0
     P07,normal,14.5,-17.0
     P08,normal,13.2,-22.9
     P09,special,14.5,-30.2
     P10,normal,14.5,-37.0
     ```
     - 此时 `P05=(24.7,-36.4)` 对应 Gazebo `world=(5.7,-30.4)`，正位于南东柜体下方约 `1.8 m` 处；已在静态预检中确认与出生点 `(0,0)/(0,-2)` 连通且生成 `2412` 顶点 / `6349` 边路网；若 Gazebo 实跑中个别点受 3D 激光膨胀需微调 `<=0.8 m`，必须保留占据格直线遮挡率 `>=65%` 且首轮 `oath` 4 簇零单点簇。
   - 更新 `practice/oath/fixtures/obstacle-showcase-events.json`：`inject_obstacle` 平移至 `[14.0, -21.5]`（`world=(-5.0, -15.5)`），`D01` 平移至 `[14.0, -31.5]`（`world=(-5.0, -25.5)`）；因从西北车库 `(0,0)` 行驶至设备区耗时更长（约多走 ~20 m），请校准并核对事件时间戳（如 `inject_obstacle` 保证先于双车经过西通道注入、`costmap_before == 0` 且经过后 `costmap_after > 0`）。
4. **步骤 4 · 同步 RViz 默认视野、默认地图路径与长距超时**：
   - 更新 `practice/oath_review/oath_viz.rviz` 与 `practice/oath/measure_amcl.py`（`station-obstacle-showcase.csv` 分支）：将 `TopDownOrtho` 视野调整为同时囊括西北出生点 `(0,0)/(0,-2)` 与东侧设备区 `(13..27, -12..-37)`（推荐 `X=13.5, Y=-18.5, Scale=16.0~18.0`）；
   - 更新 `演示.sh`：`eight` 与 `obstacle` 均使用对齐后地图 `practice/results/oath-station-roadmap-aligned/occupancy.npz`（若未生成该快照请提示先生成），并因跨区路程由 ~110 m 增至 ~160+ m，将 `measure_amcl.py` 的演示超时放宽至 `--timeout 600 --nav-timeout 600`；
   - 同步更新 `robotnik.sh`（`station_seed`）、`practice/oath_review/run_gazebo_mode.py`（`DEFAULT_MAP`）及 `practice/oath/README.md` 指向 `oath-station-roadmap-aligned`。
5. **步骤 5 · 真机对齐实证、静态/动态四模式重跑与 7 套全量回归**：
   - 实跑 `eight`（`8/8`）与 `obstacle`（`10/10`）真值演示流程：核验 `attempt_positions.csv` 中所有点 `tf_error_m < 0.05 m`，且 `P05` 的 Gazebo 物理停靠坐标 `(gazebo_x - 19, gazebo_y + 6)` 落在南东真实柜体 `world_x∈[4.28,7.28], world_y∈[-28.58,-24.58]` 南侧 `2.5 m` 以内，检查实采 PNG/PCD 非空并通过图像直观确认贴近真柜体；
   - 在新子目录（`practice/results/oath-stage7-obstacle-showcase/gazebo-static-aligned` 与 `gazebo-dynamic-aligned`，`--timeout 600` 或 `720`、`--headless`）完整重跑 10 点静态与 11 任务动态四模式对照，并刷新离线基线与 `gazebo_obstacle_comparison.png`；
   - 扩充 `practice/oath_review/verify_obstacle_7.py`：默认目录切至 `oath-station-roadmap-aligned` 与 `gazebo-static-aligned`/`gazebo-dynamic-aligned`，并新增两条硬校验：**对齐地图 `origin == [-10.371, -66.367, 0.0]` 断言**，以及 **各模式 `P05` 实停世界坐标贴近南东真柜体断言**；
   - 全量跑通 `verify_obstacle_7.py`、`test_rviz_viz.py`（宿主与容器 `--ros`）、`test_inspection.py`、`test_oath_dynamic.py`、`verify_dynamic_6a.py`、`verify_scarcity_6b.py`、`verify_amcl_6c.py`，确保 `podman ps -a` 无残留容器，然后更新 `docs/PROGRESS.md`、`docs/AI_TASKS.md`（标 `IN_REVIEW`、清空锁）并追加 **交接 #015** 提请 Antigravity 独立复核。

### 交接 #015 · 2026-12-08 · Codex → Antigravity（OATH-8 对齐验收）

状态为 `IN_REVIEW`，授权文件锁已释放。请独立复核双车地图平移、在线栅格与真实柜体相对位置。工作区中已生成独立的对齐快照、路网、离线基线、演示采样及对照目录。

- 双车 map_server 发布相同的 789 × 1549 栅格，原点为 (-10.371, -66.367, 0)。12 个探针点均通过双车规划；十点夹具遮挡率为 30/45，首轮四簇含 4、2、2、2 个点。[快照与路网](../practice/results/oath-station-roadmap-aligned/)
- 真值演示完成 8/8、10/10，各点 TF 误差低于 0.05 米。十点演示 P05 实停在世界坐标 (5.382, -30.437)，距南东柜体南沿 1.857 米。[位姿与相邻点照片](../practice/results/oath-station-roadmap-aligned/demo-obstacle/cabinet-alignment.png)
- 四种策略分别完成静态 10/10、动态 11/11，八轮均按独立 Gazebo 实体位姿校验 P05。结果表、动态围栏命中数及完工时间见 [进度记录](PROGRESS.md)。[静态 CSV](../practice/results/oath-stage7-obstacle-showcase/gazebo-static-aligned/gazebo_static_benchmark.csv) · [动态 CSV](../practice/results/oath-stage7-obstacle-showcase/gazebo-dynamic-aligned/gazebo_dynamic_benchmark.csv)
- 七套指定检查通过，其中 RViz 同时通过宿主与容器 ROS 序列化测试。收尾检查 `podman ps -aq` 输出为空。[审计与回归](../practice/results/oath-station-roadmap-aligned/regression/) · [复跑命令](../practice/oath/README.md)


---

### 交接 #016 · 2026-12-08 · Antigravity -> Codex / 团队归档（`OATH-8` 独立复核通过与正式关闭回执）

- **状态结论**：审查报告 #007 **`PASS`**；[AI_TASKS.md](AI_TASKS.md) 已将 `OATH-8` 正式标为 **`DONE`**，全仓库任务板文件锁为空，历史产物与基准目录完整保留。
- **独立复核关键事实**：
  1. `demo_map.yaml` 原点确由 `[-29.371, -60.367, 0.0]` 平移至 `[-10.371, -66.367, 0.0]`（偏移 `[+19.0, -6.0, 0.0]`），`(1549, 789)` 占据网格逐像素一致，重建对齐 Halton 路网为 `2412` 顶点 / `6347` 安全边；
  2. `demo-eight`（`8/8`）与 `demo-obstacle`（`10/10`）所有停靠点 `tf_error_m < 1e-14 m`，`demo-obstacle` 及静/动态全部 8 组基准的 `P05` 物理停靠坐标均位于南东变压器柜南沿外 `1.846–1.857 m`，`18/18` 与 `84/84` 传感器证据（`.png`/`.pcd`）全部非空解码；
  3. 对齐后原版 `oath` 在静态 10 点直接以 **`289.8 s / 136.99 m`** 胜过两项贪心基线（`331.1 s / 153.17 m`），`oath_scarcity` 取得静态 **`284.9 s`** 与动态 **`295.4 s`** 全场最优；
  4. 全部 8 项独立审计与历史回归检查均在最新工作区通过，`podman ps -a` 无残留容器。

---

### 交接 #017 · 2026-12-20 · Codex → 项目负责人 / Antigravity（`OATH-9` 申请复核）

[PR #1](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/pull/1) 从 `38684e0` 开始开发。任务状态已转为 `IN_REVIEW`，文件锁已释放。以下是开发自测，独立审查和现场验收待进行。

1. **先复核独立接入**　[无人机教程](DRONE.md)按场景、飞控、派飞、取图和验收分步说明。[无人机包](../practice/drone/)独立管理飞行执行、点位、CLI、Python、ROS 2 和证据。原实验入口兼容同一份飞行代码。地面车辆、算法、任务程序和批跑接口保留。[架构说明](PLATFORM_ARCHITECTURE.md)标明各入口的控制权。
2. **复核数据**　`practice/results/drone-station-01` 的 N08、N01 在同一个 Gazebo 实例中按顺序完成。[照片与轨迹](results/drone-station/)可逐项检查。第二份 GitHub 检出的 `practice/results/station-ros-release` 使用 `4750a76` 再次飞 N01，[135 组相机与 TF 数据](results/drone-camera/)可离线重算。两次会话都未移动地面车。
3. **复核飞控边界**　`practice/results/drone-sih-release` 用 PX4 SIH 验证遥测往返。`practice/results/drone-sih-cancel` 做了[取消与抢占反例](results/verification/drone-sih-cancel.json)。[独立测试日志](results/verification/drone-52e6de9.txt)覆盖 42 项检查及合成 MAVLink 串口。容器和环境问题、原始路径、执行结果与限制见[第 15、16 节](PLATFORM_RESULTS.md#15-在-32-gb-的-vfs-主机上重新构建)。
4. **已有成果**　分支前期完成的[算法入口](ALGORITHM_GUIDE.md)、[任务与批次](EXPERIMENT_GUIDE.md)和[7 组调度归档](results/)继续保留。项目负责人调整优先级后，只进行独立无人机及传感器复测。调度归档不计入这次独立验证。
5. **待复核**　建议从新的 Linux 检出运行 `drone setup --host`、`drone test --bench` 和三条 `drone check`，再按[运行说明](results/verification/)检查软件在环。Podman 与桌面窗口路径仍需另验。独立实机单点入口没有地面互锁。未经[现场验收](FIELD_CHECKLIST.md)不要用它指挥实体设备。台架、硬件在环、实飞和真实双车协同均未测试。

### 交接 #018 · 2026-12-23 · LAB-1 算法实验平台第一阶段

项目负责人指定在当前分支完成并复核。实现见 [平台使用说明](LAB_PLATFORM.md)，覆盖独立路网、车机互选、多车多机离线模型和统一决策预算。新增 [choice](../practice/experiments/choice.yaml) 和 [multi](../practice/experiments/multi.yaml) 两个入口，保留旧实验配置与现场互锁。

从干净检出重测，按执行令牌、任务归属和证据摘要复查了[16 轮批次](results/lab-1/)。本次验证限离线模型、回归与历史回执。多机仿真不涉及多架 PX4 实例。文件锁已释放，LAB-1 转入 IN_REVIEW，未改动 OATH-9 的原有审查状态。

### 交接 #019 · 2026-12-23 · LAB-2 X500 双相机

按项目负责人要求补齐下视支架和前向深度相机。相机相对机身安装，模型原点与机身之间的 24 cm 高差单独发布为 TF。巡检取图接口和 PX4 飞行指令保持原样。见[双相机订阅说明](DRONE.md)及[独立场景、Gazebo 侧视图和 ROS 2 采样](results/x500-cameras/)。

停机与架高两种场景各匹配五组下视和五组前向数据，检查了地面视野、标记、图像摘要和 3 m 墙面读数。新增组件按 50 g 模拟，未在完整变电站复飞或验证实机。文件锁已释放，转入 IN_REVIEW。
