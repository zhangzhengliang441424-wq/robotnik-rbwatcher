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
