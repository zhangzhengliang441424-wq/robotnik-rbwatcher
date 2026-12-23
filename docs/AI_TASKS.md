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
| `OATH-1` | OATH Stage-1 复现 | 平台复核、参考源码审计及独立 MAPD 测试 | `DONE`（R1–R4 转入 `OATH-2b`） | Codex | 无（已释放） | [PROGRESS.md](PROGRESS.md) |
| `OATH-2a` | 变电站地图适配 | 用双车实际栅格构建无碰撞 Halton 路网 | `DONE` | Codex | 无（已释放） | `OATH-1` |
| `OATH-REV-1` | 独立分析与审查 | 论文/源码分析、Stage-1 & OATH-2a 独立核验、可视化与实验方案 | `DONE` | Antigravity | 无（独立目录 `practice/oath_review/`） | `OATH-1`, `OATH-2a` |
| `OATH-2b` | 动态事件与变电站调度内核 | R7/R8 竞标与离图整改，R10 指标口径（`a03d493` + 6/6 动态回归） | `DONE` | 协同收口 | 无（已释放） | Antigravity 审查 #002 |
| `OATH-3` | OATH Stage-2 ROS 2 集成 | 双车执行闭环、服务、状态广播与 8 点 8/8 稳定性 | `DONE` | 协同收口 | 无（已释放） | `OATH-2b` |
| `OATH-4` | 可视化与端到端独立验收 | RViz 分层 Marker 节点、实时 7 话题验收与 Case 1–6 全通过 | `DONE` | Antigravity | 无（已释放；代码位于 `practice/oath_review/`） | `OATH-3` |
| `OATH-5` | Table IV/V 变电站对照实验 | 12 点离线 3 模式基准 + 8 点 Gazebo 3 模式实跑 8 指标统计 | `DONE`（静态 Gazebo + 离线双场景） | Antigravity（接管收口） | 无（已释放） | `OATH-3`, `OATH-4` |
| `OATH-6a` | 动态 Gazebo 三模式对照 | 固定仿真时钟下的物理障碍、动态加单、优先级与上下线 | `DONE` | 协同收口（Review #003 PASS） | 无（已释放） | [PROGRESS.md](PROGRESS.md), [REVIEW.md](REVIEW.md) |
| `OATH-6b` | 面向 R9 的 OATH 稀缺感知消融 | 类型分离、稀缺竞标惩罚和离线及 Gazebo 验证 | `DONE` | 协同收口（Review #004 PASS） | 无（已释放） | [PROGRESS.md](PROGRESS.md), [REVIEW.md](REVIEW.md) |
| `OATH-6c` | 长距 AMCL 与论文扩展收口 | 受限离图近邻吸附恢复、AMCL 实机定位对照与 LTL-D*/LLM 评估 | `DONE` | 协同收口（Review #005 PASS） | 无（已释放） | [PROGRESS.md](PROGRESS.md), [REVIEW.md](REVIEW.md) |
| `OATH-7a` | 障碍设备区展示场景与对照 | 变电站变压器间隔 10 点跨障夹具、离线与 Gazebo 四模式实测及对比图 | `DONE` | 协同收口（Antigravity 接管完结 + Review #006 PASS） | 无（已释放） | [AI_HANDOFF.md · 交接 #013](AI_HANDOFF.md) |
| `OATH-7b` | RViz 分簇包络与首轮对照升级 | 修复 2 点巨圆/偏角中心，改为圆角胶囊/外扩凸包并叠加首轮分簇半透明外框 | `DONE` | 协同收口（Antigravity 接管完结 + Review #006 PASS） | 无（已释放） | [AI_HANDOFF.md · 交接 #013](AI_HANDOFF.md) |
| `OATH-8` | 地图坐标系对齐与跨障重标定 | 修复 `fleet` 模式 `demo_map.yaml` 原点 `(-19,+6)` 错位，对齐 RViz 与 Gazebo 真机位置并重验 8/10/11 任务 | `DONE` | 协同收口（Review #007 PASS） | 无（已释放） | [AI_HANDOFF.md · 交接 #014](AI_HANDOFF.md) |
| `LAB-1` | 通用算法验证平台 | 可选执行方式、可配置车机、计算预算、回归 | `IN_REVIEW` | Codex | 无（已释放） | [复核记录](results/lab-1/) |
| `LAB-2` | X500 感知 | 修复下视挂载、增加前视深度相机 | `IN_REVIEW` | Codex | 无（已释放） | [挂载复核](results/x500-cameras/) |
| `OATH-9` | 空地协同与复现性 | PX4 多旋翼接入、干净环境复现、分级验证 | `IN_REVIEW` | Codex | 无（已释放） | `OATH-8` |
| `T0` | 早期基线梳理 | 全局项目架构梳理、功能现状核查与建立 `docs/` 协作机制 | `DONE` | Antigravity | 无（已释放） | 无 |
| `T1`–`T5` | （已归档让位于 OATH 主线） | 早期通用策略框架规划（相关需求已并入 `OATH-2b`–`OATH-5`） | `ARCHIVED` | — | 无 | `T0` |

---

## 任务详细规格与验收索引


### `OATH-9` · PX4 多旋翼与双车协同（2026-12-15）

- 项目负责人指定 PX4 多旋翼，基线为 `38684e0`，开发分支为 `codex/oath-9-air-ground`。由 Codex 认领开发，已交接复核。独立飞行入口见[无人机指南](DRONE.md)。
- 验收范围包括干净环境的双车回归、空中任务能力隔离与令牌、传感器证据、PX4 软件在环航程、故障分支和实机部署说明。在线巡检应能在未安装 Gurobi 时启动。
- 仿真使用本地飞控进程。物理链路默认只读，现场飞手授权与确认接管后才能执行限定任务。台架、飞行与现场验收分别记录，不将仿真计作实飞。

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
- **2026-11-28**：项目主线切换至 OATH 论文复现；Codex 完成 `OATH-1` 与 `OATH-2a`。Antigravity 完成 `OATH-REV-1`（`DONE`）独立复核（`OATH-1` 与 `OATH-2a` 通过并标记 `DONE`），拆出 `OATH-2b`（`READY_FOR_CODEX`）及 `OATH-3`–`OATH-5`，归档原 `T1`–`T5`。
- **2026-11-28**：Codex 提交 `OATH-2b` 与 `OATH-3` 核心闭环（`c229799`、`8130502`、`3c72583`、`4b827a6`）；Antigravity 完成审查报告 #002（定位 `R7`/`R8`）、变电站 Case 1–6 动态测试、3 模式离线对照、`live` 日志交叉审计，并在 `practice/oath_review/` 完成 `OATH-4` RViz 观察者节点与容器序列化单测（写入交接 #004）。
- **2026-11-28**：Codex 完成 `R7`/`R8`/`R10` 关键修复与定位标定（`a03d493`、`460ef9d`、`031b476`）及 8 点夹具雏形；因 Codex 额度接近耗尽，Antigravity 正式接管收尾：复验 Case 1–6 全 6/6 PASS，定位并校准 `SmacPlanner2D/PositionGoalChecker` 联合容差（`0.15/0.30`）与 `station-eight.csv` 激光边缘点位，完成 `OATH-4` 实时 7 话题 RViz 验收及 `OATH-5` 8 点 Gazebo 三模式全 8/8 受控对照实验，`OATH-2b`–`OATH-5` 全部标为 `DONE`、释放全部文件锁并提交交接 #005，拆分 `OATH-6` 待 Codex 回归认领。
- **2026-11-28**：Codex 回归认领并完成 `OATH-6a` 动态 Gazebo 三模式实机对照（`1126927`/`39f73f4`），Antigravity 运行 [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py) 完成独立全量复核（审查报告 #003 `PASS`），关闭 `OATH-6a`（`DONE`）并在 [AI_HANDOFF.md · 交接 #007](AI_HANDOFF.md) 激活 **`OATH-6b`（`READY_FOR_CODEX`）**。
- **2026-11-28**：Codex 完成 `OATH-6b` 稀缺能力感知消融 `oath_scarcity`（`806d224`/`dabe741`），Antigravity 运行 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) 完成离线 12 点与 Gazebo 静/动态四模式全量审计（审查报告 #004 `PASS`），关闭 `OATH-6b`（`DONE`）并在 [AI_HANDOFF.md · 交接 #009](AI_HANDOFF.md) 激活 **`OATH-6c`（`READY_FOR_CODEX`）**。
- **2026-11-28**：Codex 完成 OATH-6c 的限距接图恢复、真实 AMCL 实跑和 LTL-D*/LLM 边界评估。八点通过，十二点保留 8/12 截止证据。交接 #010 请求独立复核。
- **2026-11-28**：Antigravity 运行 [verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py) 完成 `OATH-6c` 全量独立审计及全项目 5 套回归脚本全通过（审查报告 #005 `PASS`），正式将 `OATH-6c` 标为 `DONE` 并于 [AI_HANDOFF.md · 交接 #011](AI_HANDOFF.md) 发布项目核心复现结项验收回执（`OATH-1`–`OATH-6c` 全关闭）。
- **2026-12-03**：针对用户现场实测指出的开阔区缺乏障碍、小点数分簇退化与 RViz 2 点巨圆偏置问题，Antigravity 完成真地图跨障选点几何排查，并将 `OATH-7a`（跨变压器 10 点障碍区展示场景）与 `OATH-7b`（RViz 胶囊包络 + 中心标签 + 首轮外框保留）置为 `READY_FOR_CODEX` 派发给 Codex（[AI_HANDOFF.md · 交接 #012](AI_HANDOFF.md)），同步交付六周循序渐进汇报指南 [WEEKLY_REPORT_PLAN.md](WEEKLY_REPORT_PLAN.md)。

- **2026-12-05**：Codex 推进 `OATH-7a` / `OATH-7b` 途中额度耗尽，Antigravity 接管完成全部收口与实机验证：升级 RViz 炭灰低透底图、高对比色盘、`0.18 m` 胶囊/凸包线框、`0.58 m` 任务光环与 `[R1]` 首轮叠加标签，并扩展 `measure_amcl.py --mode` 与 `演示.sh [eight|obstacle] [mode]`（开跑前静候 1.5 s 缓存首轮）；为 `run_gazebo_dynamic.py` 增加可选 `--headless`（验证相机 `1280x720` 与 3D 激光 `16x900` 无头正常发布）及近障 `<= 5.0 m` 代价层递增探测，完成静态 10 点（`gazebo-static-v3`，四模式全 `10/10`、`oath_scarcity` `214.9 s` 最快）与动态 11 任务（`gazebo-dynamic-v4`，四模式全 `11/11`、`costmap 0 -> 34/38/49/35`）；同步确认 `mode=oath` 实时 7 个 `/oath/viz/*` 话题收齐（`clusters: 27`）并生成几何预览图；[verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py) 与全部 6 套宿主/容器回归均全数 PASS，提交审查报告 #006（`PASS`）与交接 #013，正式关闭 **`OATH-7a` / `OATH-7b`（`DONE`）** 并释放全部文件锁。

- **2026-12-07**：用户在实测 `bash 演示.sh obstacle oath`（`老师演示-20261207-184420`）时发现 RViz 中 `P05` 与 Gazebo 实体变压器柜位置严重错位；Antigravity 核查三维模型、地图 YAML 与实机定位日志后确认：`navigation.launch.py` 在双车 `fleet` 模式下未对 `demo_map.yaml` 原点 `[-29.371, -60.367, 0]` 施加与 `spawn_xy=[-19, 6]` 匹配的 `(+19.0, -6.0)` 平移，导致 RViz `/robot/map` 与 Gazebo 物理世界系统性偏移 `(-19.0 m, +6.0 m)`。现新建 **`OATH-8`（`READY_FOR_CODEX`）** 并于 [AI_HANDOFF.md · 交接 #014](AI_HANDOFF.md) 交付完整修复方案与验收清单，交由 Codex 认领执行。

- **2026-12-08**：Codex 完成 `OATH-8`（双车 `fleet` 模式下 `demo_map.yaml` 原点 `(+19.0, -6.0)` 对齐至 `[-10.371, -66.367, 0.0]`、重建 `oath-station-roadmap-aligned`、平移 10 点障碍夹具/事件表/RViz 视野、新增 `OATH_RECORD_TRUTH=1` 与 `P05` 柜体停靠硬校验并重跑全套 8/10/11 任务演示与对照）；Antigravity 完成独立审计（审查报告 #007 `PASS`，全部 8 项独立与历史回归检查均零报错通过），提交交接 #016 并正式将 **`OATH-8` 标为 `DONE`**、释放全部文件锁。

- **2026-12-20**　Codex 将 `OATH-9` 转入 `IN_REVIEW` 并释放文件锁。按项目负责人最新要求，独立无人机接入和验收不再启动 OATH。保留原有三组对照、批跑和本分支较早的验证记录。详见[交接 #017](AI_HANDOFF.md)、[飞行核验](PLATFORM_RESULTS.md#16-独立无人机接入)和 [PR #1](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/pull/1)。无实体飞行结论。

- 2026-12-23　LAB-1 按项目负责人要求实施，开发和干净检出复测完成。文件锁已释放，保留 PR 审查流程。
