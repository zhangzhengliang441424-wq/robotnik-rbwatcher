# 待办任务与认领记录

本文档是团队（**Antigravity** & **Codex**）的唯一任务看板与文件锁定协调表。

## 协作流程与状态说明

- **状态流转**：`TODO` -> `READY_FOR_CODEX` -> `IN_PROGRESS` -> `IN_REVIEW` -> `DONE`（受阻记 `BLOCKED`）
- **认领与防冲突规则**：
  1. Codex 每次仅认领处于 `READY_FOR_CODEX` 的任务，开工前先将本表中对应任务的 `状态` 改为 `IN_PROGRESS`、填写 `当前认领人` 与 `锁定文件`。
  2. **绝对禁止两人同时修改同一个文件**；若发现任务所需文件正被锁定，必须先暂停并在 [AI_HANDOFF.md](AI_HANDOFF.md) 沟通。
  3. Codex 完成后将状态改为 `IN_REVIEW`，清空文件锁，并在 [AI_HANDOFF.md](AI_HANDOFF.md) 追加交接记录；Antigravity 审查并复核验证结果后将其标记为 `DONE`，同时激活下一任务。

---

## 任务看板总览

| 任务 ID | 对应研究目标 | 任务名称 | 状态 | 当前认领人 | 锁定文件 | 依赖 |
|---|---|---|---|---|---|---|
| `OATH-1` | 论文独立复现 | 平台复核、参考源码审计及独立 MAPD 测试 | `IN_REVIEW` | Codex | 无（已释放） | [PROGRESS.md](PROGRESS.md) |
| `OATH-2a` | 变电站地图适配 | 用双车实际栅格构建无碰撞 Halton 路网 | `IN_REVIEW` | Codex | 无（已释放） | [PROGRESS.md](PROGRESS.md) |
| `T0` | 目标 1–5 | 全局项目架构梳理、功能现状核查与建立 `docs/` 协作机制 | `DONE` | Antigravity | 无（已释放） | 无 |
| `T1` | 目标 3、4 | 构建可插拔异构任务分配策略框架 + 解除巡检静态重分配限制 + 单测 | `READY_FOR_CODEX` | 待 Codex 认领 | 预计：`allocation.py`、`dispatcher`、`platform.launch.py`、`test/test_allocation.py` | `T0` |
| `T2` | 目标 2、3 | 双车共享任务池自主巡检（从静态 `patrol_routes` 升级为全站动态任务池与负载协同） | `TODO` | — | — | `T1` |
| `T3` | 目标 4 | 自主异常事件检测与触发重分配（导航停滞/超时、连续失败、采样异常自动改派） | `TODO` | — | — | `T1` |
| `T4` | 目标 3、4 | 科研级多策略批量对照与统计汇总框架（扩展 `verify.py`，分离冷启动故障统计） | `TODO` | — | — | `T1`, `T3` |
| `T5` | 目标 5 | 多机器人协同决策闭环（感知异常自动触发复核工单 + 双车空间防冲突/防死锁协调） | `TODO` | — | — | `T2`, `T3` |

---

## 任务详细规格与验收索引

### `T0` · 全局架构梳理与协作建档（`DONE`）
- **完成人**：Antigravity（2026-11-28）
- **产出物**：
  - [PROJECT_ANALYSIS.md](PROJECT_ANALYSIS.md)
  - [AI_HANDOFF.md](AI_HANDOFF.md)
  - [AI_TASKS.md](AI_TASKS.md)
- **说明**：未修改任何 `src/workshop/` 或 `practice/` 代码文件。

---

### `T1` · 可插拔异构任务分配策略框架与巡检动态改派解耦（`READY_FOR_CODEX`）
- **目标**：
  1. 在 `practice/fleet_ws/src/station_fleet/scripts/allocation.py` 建立策略注册表 `POLICIES`（`static`、`dynamic`、`greedy_eta`、`skill_aware`）及候选评分接口 `score_candidates()`。
  2. 在 `practice/fleet_ws/src/station_fleet/scripts/dispatcher` 传入车辆统计上下文、校验 `POLICIES`、并解除巡检点中断时在动态策略下强制锁定原车的硬编码（同时修正接手车辆在 `Patrol.rows` 中的归属同步与原车恢复后的续接）。
  3. 同步更新 `practice/fleet_ws/src/station_fleet/launch/platform.launch.py` 的 `policy` 参数选项。
  4. 新增 `practice/fleet_ws/src/station_fleet/test/test_allocation.py` 单元测试。
- **详细技术方案与验收标准**：见 [AI_HANDOFF.md · 交接 #001](AI_HANDOFF.md#交接-001--2026-11-28--antigravity---codex)。

---

### `T2` · 双车共享任务池自主巡检（`TODO`，待 T1 验收后细化派发）
- **对应目标**：目标 2（双机器人自主巡检）、目标 3（异构分配）
- **预期文件范围**：`station.yaml`、`dispatcher`、`Patrol` 状态机
- **核心方向**：
  - 将 `station.yaml` 的静态分车 `patrol_routes` 演进为共享任务池（支持标注设备 ID、坐标 `xy`、观测目标 `look_at_xy`、技能需求 `rgb`/`lidar`/`visit` 与优先级），探索逐步接入全站设备点位（对齐 `equipment-route.yaml` 的 8 组设备）；
  - 车辆空闲时从共享池动态认领下一个最优可行任务，彻底消除按车静态分割路线导致的“单车停摆/部分漏检”问题。
- **验收方向**：任意一台车全程在线或中途下线时，只要另一台车具备技能，共享池中全部可用点位应实现动态接管与最大化覆盖完成，并生成完整 `report.csv`。

---

### `T3` · 自主异常事件检测与触发重分配（`TODO`，待 T1 验收后细化派发）
- **对应目标**：目标 4（异常事件触发任务重新分配）
- **预期文件范围**：`dispatcher`、`console`（如有必要）、新增 `anomaly_monitor.py`（若拆模块需更新 `CMakeLists.txt`）
- **核心方向**：
  - 除外部手动/定时 `offline` 注入外，在调度器 `tick()` 中基于 Nav2 `NavigateToPose` feedback 监测导航停滞超时（例如位姿持续未进展或超出 `ETA * 因子 + 缓冲`）、连续 `aborted`、以及 `sampling` 传感器超时（15s）；
  - 触发自动软降级/临时下线并驱动 `finish()` + `retry_pending()` 进行跨车重新分配；
  - 将人工“故障恢复”与自动“故障检测”统一为结构化异常事件记录写入 trace CSV。
- **验收方向**：在模拟障碍物堵路/导航超时或传感器静音注入场景下，无需人工调用 `/fleet/*/available`，调度器能自主检测异常、取消卡死目标并改派给另一台可用车完成任务。

---

### `T4` · 科研级多策略批量对照与统计汇总框架（`TODO`）
- **对应目标**：目标 3、目标 4（科研实验评估）
- **预期文件范围**：`practice/verify.py` 或新增 `practice/benchmark.py`
- **核心方向**：
  - 支持对多种策略（`static`、`greedy_eta`、`skill_aware` 等）与多种异常场景执行 $N$ 轮重复仿真；
  - 将 `robot_2` 冷启动失败单独记录为 `startup_failed`，不混入调度策略指标；
  - 自动从 trace CSV 与巡检 report 提取汇总指标：任务完成率、事件后等待改派时间、任务总仿真耗时、单车任务分布均衡度，输出可读的 CSV 与 Markdown 实验对照表。
- **验收方向**：跑通至少 2 种策略各多轮自动化对比试验，并产出可复现的真实结果目录与统计汇总报告。

---

### `T5` · 多机器人协同决策闭环（`TODO`）
- **对应目标**：目标 5（多机器人协同决策）
- **预期文件范围**：新增 `practice/fleet_ws/src/station_fleet/scripts/coordinator.py`（同步更新 `CMakeLists.txt`）、`dispatcher`
- **核心方向**：
  - **感知联动协同复核**：将目前依赖人工按 `v`/`n` 的联合复核工单升级为支持自动/半自动触发闭环（例如根据图像清晰度/遮挡/人员或目标检测结果触发协同复核事件，自动唤醒另一台异构车补充点云或拍照）；
  - **双车防冲突与死锁协调**：在 `coordinator.py` 中基于双车实时 TF 位置与目标坐标做安全区互斥/优先通行仲裁，避免窄通道对向死锁。
- **验收方向**：双车在共享通道和交叉目标下无碰撞死锁，且能演示“一号车发现需复核条件 -> 自动触发二号车协同补采”的完整闭环日志与证据产物。

---

## 认领变更日志

- **2026-11-28**：Antigravity 完成 `T0`（`DONE`），创建 `T1`–`T5` 规划表并将 `T1` 置为 `READY_FOR_CODEX`。
