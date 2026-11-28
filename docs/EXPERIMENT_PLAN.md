# OATH 变电站双机器人对照实验与仿真验收方案

> 设计人：Antigravity（科研分析师 / 独立验证工程师）  
> 最后更新：2026-11-28  
> 参考基准：OATH 论文 Section VI–VII（Table I、Table IV、Table V）及变电站双 RB-Watcher 平台

---

## 1. 实验设计原则与受控变量 `[方案冻结 / 待执行]`

为保证在 Gazebo 变电站场景中复现论文对照实验的科学性与可重复性，所有对比组**必须严格锁定以下受控环境条件**：

| 受控变量 | 固定取值 / 来源 |
|---|---|
| **仿真世界与地图** | `electrical_substation.world` + 工作坊 5 cm 栅格 `demo_map.yaml`（789×1549，原点 `(-29.371, -60.367)`，`robot_map`） |
| **启动方式与域隔离** | 统一通过 `bash robotnik.sh start fleet`（ROS Domain 44，`rb-fleet` 容器）从**相同出生点重启新世界**，禁止在上轮终点直接重测 |
| **双车配置与异构能力** | 一号车 `robot`：出生点 `(-19, 6)`（`robot_map` `(0.0, 0.0)`），最大线速度 `0.50 m/s`，技能 `[visit, rgb]`；<br>二号车 `robot_2`：出生点 `(-19, 4)`（`robot_map` `(0.0, -2.0)`），最大线速度 `0.25 m/s`，技能 `[visit, lidar]` |
| **Nav2 参数** | 统一采用 `navigation.launch.py` 生成的 `NavfnPlanner` + `RotationShimController`/DWB + 前向激光障碍层，不单独调参偏袒某算法 |
| **任务点集** | 采用已通过 `probe_station.py` 双车可达校验的变电站 12 点集合（8 个普通巡查点 + 4 个特殊点，见 `station-nav-probe.csv`）及后续扩展 15–20 点规模集；相同随机种子下各组任务坐标、类型、优先级完全一致 |
| **冷启动故障隔离** | 若出现 `robot_2/bt_navigator` 生命周期超时等仿真启动失败，单独记录为 `startup_failed` 并重启计数，**绝不计入算法分配指标或导航失败次数** |

---

## 2. 三组核心对照实验（参考 Table IV & Table V）

为对齐论文中 **KAN（欧氏距离）**、**KAM/Dijkstra 最近邻** 与 **OATH（三阶段障碍感知）** 的消融结构，在变电站双车平台上设计三组严格受控的对照策略（均执行相同的底层 Nav2 导航与传感器采样器）：

| 实验组 | 分配算法定义 | 距离度量 | 簇/批次策略 |
|---|---|---|---|
| **Baseline 1 · 欧氏距离最近分配（`euclid_nearest`）** | 空闲车辆就近认领满足能力约束且**欧氏直线距离 / 车速**最小的单任务（对应论文 KAN 中的欧氏近邻思想） | $\frac{\|\mathbf{p}_r - \mathbf{p}_\tau\|_2}{v_r}$ | 无障碍感知聚类、无批次优化，单任务贪心 |
| **Baseline 2 · 障碍感知距离最近分配（`dijkstra_nearest`）** | 空闲车辆认领满足能力约束且**Halton-Dijkstra 可通行距离 / 车速**（或 `ComputePathToPose` 路网距离）最小的单任务 | $\frac{\delta(\mathbf{p}_r, \mathbf{p}_\tau)}{v_r}$ | 有障碍感知单点代价，无多点凝聚聚类与 MILP 排序 |
| **Ours · OATH 三阶段任务分配（`oath_3stage`）** | 自适应 Halton 路网 + 障碍感知凝聚聚类（$K \ge 3$）+ CWA 加权拍卖（按车速转行程时间）+ MILP 簇内子集与最优排序 + 异步重聚类 | $\frac{\delta(u, v)}{v_r}$ | 完整三阶段闭环，可消融测试 `batch_size ∈ {1, 2, 3}` 与高优/障碍动态响应 |

> **可选扩展上界对照（参照 Table V）**：在离线规划层额外运行全局集中式 MILP（设置 600 s 时限）求解静态全局下界（Gap to MILP / LB），量化 OATH 层次近似在变电站地图上的求解速度与路径质量折中。

---

## 3. 八项定量评价指标与采集口径

所有指标均以 ROS 仿真时钟 `/clock`（`sim_s`）与真实位姿 TF（`robot_map -> {robot}_base_link`）为统计基准，禁止仅用虚拟估算值替代真实仿真指标：

| 序号 | 指标名称 | 精确计算公式 / 采集口径 | 数据源 |
|---:|---|---|---|
| **1** | **任务完成率（%）** | $\frac{N_{\text{succeeded}}}{N_{\text{total}}} \times 100\%$（需到达且完成对应技能采样 PNG/PCD） | 调度器 trace CSV / `report.csv` |
| **2** | **累计实际行驶距离（m）** | $\sum_{r \in \mathcal{R}} \sum_{t} \|\mathbf{p}_r(t+\Delta t) - \mathbf{p}_r(t)\|_2$（采样间隔 $\le 0.2\text{ s}$ 积分过滤 TF 抖动） | `/tf`（`robot_map -> {robot}_base_link`） |
| **3** | **任务总完成时间（sim_s）** | $t_{\text{last\_finish}} - t_{\text{mission\_start}}$（末台车完成末项采集的仿真时间差，对应论文 $T_{\text{total}}$） | trace CSV（`sim_s`） |
| **4** | **算法求解时间（wall_s）** | 汇总每轮构图更新（如发生）+ 聚类 + CWA + MILP 求解的 `perf_counter()` 墙钟耗时（对应论文 $T_{\text{alloc}}$） | 调度器内部计时日志 |
| **5** | **任务重分配次数** | 统计“已进入待派/簇内序列或正在执行，因异步重聚类、动态新任务、障碍阻断、优先级变更或故障触发改派”的总次数 | trace CSV（`reassign` / `recluster` 事件） |
| **6** | **特殊任务等待时间（sim_s）** | $\frac{1}{|\mathcal{P}_{\text{special}}|} \sum_{i \in \mathcal{P}_{\text{special}}} (t_{\text{dispatch},i} - t_{\text{release},i})$（特殊相机/激光任务或高优任务从入池到首次实际派发的等待时间） | trace CSV |
| **7** | **机器人空闲时间（sim_s）** | 每台车从任务开始到全局任务结束期间处于 `idle`（无激活导航或采样 Goal，不含 `offline` 注入期）的累计仿真时长 | trace CSV + 周期状态采样 |
| **8** | **导航失败次数** | 统计底层 Nav2 返回 `STATUS_ABORTED`、`STATUS_REJECTED` 或触发进度超时中止的次数（冷启动失败不计入） | Nav2 Action 结果 + trace CSV |

---

## 4. 六类功能测试与 Gazebo 验收标准（Case 1–Case 6）

Stage-1 已在 `practice/oath_review/test_oath_cases.py` 自动化验证 Case 1、Case 5 与 Case 6a；Stage-2 集成后须在 Gazebo + RViz 中逐一通过下列端到端验收：

| 测试案例 | 类别 | Gazebo 场景触发操作 | 必须观察到的验收证据 |
|---|---|---|---|
| **Case 1：正常异构分配** | 论文复现 | 启动 `rb-fleet`，下发 12 点站内混合任务（8 `normal` + 4 `special`） | 两车严格按能力分工，RViz 显示 Halton 路网、多色任务簇与访问顺序；所有点位完成且生成 `report.csv` 与对应 PNG/PCD，无能力违例或重复采集。 |
| **Case 2：执行中动态新增任务** | 论文复现 | 任务进行中调用 `/oath/add_task` 在远端通道插入 1 个新特殊任务 | 调度器在空闲/下一轮增量插入节点并更新局部路网，不中断未受影响车当前动作，重聚类后由具备对应技能的车完成新任务，RViz 即时出现新点位 Marker。 |
| **Case 3：新增障碍物后路径与距离更新** | 论文复现 | 行进中调用 `/oath/inject_obstacle` 在某段通道注入虚拟障碍并同步在 Gazebo 生成路障 | OATH 路网实时删边并清空距离缓存，无 `inf` 聚类崩溃；受阻路线触发重规划/重新计算绕行距离，Nav2 规划路径与 RViz 路网同步绕行，任务最终完成。 |
| **Case 4：修改任务优先级** | 论文复现 | 运行中调用 `/oath/set_priority` 将远端待执行任务设为 `high` | 高优先级任务得分权重提升/进入抢占队列，兼容车辆在完成当前动作或立即重规划后优先前往该任务，CSV 记录重排前后序列变化。 |
| **Case 5：先完工车辆触发剩余任务重聚类** | 论文复现 | 快速一号车（`0.50 m/s`）先完成首批任务，此时慢速二号车（`0.25 m/s`）仍在途中 | 调度器无需等待二号车结束，立刻基于剩余未分配池重新凝聚聚类并单独给一号车竞标派发下一批任务，`rounds.csv` 记录单车异步接单轮次。 |
| **Case 6a：能力不兼容任务处理** | 论文复现 | 剩余簇内仅剩 `lidar` 任务且此时仅一号车（`[visit, rgb]`）空闲 | CWA 返回 `score=0`、MILP 返回空路线，一号车保持安全等待/不越权接单，待二号车空闲后自动承接完成。 |
| **Case 6b：导航失败与车辆掉线恢复** | 论文（`task_fail`）+ **扩展（故障恢复）** | ① 模拟目标点被堵导致 Nav2 `ABORTED`；② 调用 `/fleet/{robot}/available False` 模拟掉线 12 s 后恢复 | 调度器自动取消失效目标，将未完成任务退回任务池重聚类并由另一台兼容车接手（若存在共同技能 `visit`）；掉线与重派全程写入 CSV，**实验报告中与基础无故障指标分开列报**。 |

---

## 5. 执行与统计自动化建议

- **重复次数**：三组对比实验在相同种子集下各至少运行 **3–5 轮**独立 Gazebo 仿真（统计均值与标准差，并附每轮 `practice/results/` 原始目录）。
- **与现有 `verify.py` 兼容**：由独立评估脚本读取调度器统一输出的 `events.csv`、`assignments.csv`、`trajectory.csv` 与 `report.csv`，自动产出对照汇总表（CSV + Markdown），不得人工修改任何原始数字。
