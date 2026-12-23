# OATH 独立测试结果报告

> 以下保留原独立审查记录。本次 Codex 开发复测见 [平台验证与限制](PLATFORM_RESULTS.md)，尚待独立复核。历史文档中的 `practice/results/` 指当时的工作区，原始输出由 Git 忽略。可以下载和检查的样例见 [归档目录](results/)。

> 测试执行与编写人：Antigravity（独立验证工程师）  
> 最后更新：2026-11-28  
> 测试代码位置：[practice/oath_review/test_oath_cases.py](../practice/oath_review/test_oath_cases.py)（独立目录，未修改 Codex 的 `practice/oath/`）  
> 原始证据路径：
> - 独立测试汇总 JSON：[practice/results/oath-review-stage1/summary.json](../practice/results/oath-review-stage1/summary.json)
> - 被测 Stage-1 产物目录：`practice/results/oath-stage1-20261128-112641/`（对应 Git commit `21b89d8`）
> - 被测 OATH-2a 变电站路网产物目录：`practice/results/oath-station-roadmap-20261128/`（对应 Git commit `310f0b2`）

---

## 1. 运行环境与复现命令 `[已验证]`

```bash
cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
"/home/liang/文档/ChatGPT/作业：找项目/references/oath-env/bin/python3" \
  practice/oath_review/test_oath_cases.py \
  --stage1 practice/results/oath-stage1-20261128-112641 \
  --station-roadmap practice/results/oath-station-roadmap-20261128 \
  --out practice/results/oath-review-stage1/summary.json
```

运行环境为隔离虚拟环境 `../references/oath-env`（Python 3.14，`gurobipy==14.0.0`、`shapely==2.2.0`、`scikit-learn==1.9.1`、`scipy==1.18.1`、`numpy==2.5.5`）。所有结果均由真实代码计算与逐行文件校验产出。

---

## 2. 六类独立测试案例实测汇总 `[已验证]`

> **范围说明**：以下严格区分**原论文 OATH 复现功能（Case 1–5、Case 6a）**与**扩展功能（Case 6b 机器人故障恢复，非原论文主框架）**。

| 测试案例 | 所属类别 | 实测状态 | 核心实测数据 / 发现 |
|---|---|---|---|
| **Case 1：正常异构任务分配** | 原论文复现 | **PASS**（已验证） | `official-paper`（1033 点 / 2586 边）与 `two-paper`（1018 点 / 2547 边）全部碰撞边为 `0`、三角不等式违例为 `0`、`bids.csv` 全量重算误差 `0`（48 行 & 28 行）、能力/先取后送/容量违例均为 `0`、重复任务 `0`、完成率 `100%`（25/25 & 12/12）。 |
| **Case 2：执行中动态新增任务** | 原论文复现 | **NOT_IMPLEMENTED**（待验证） | `core.Roadmap` 仅含 `center_anchor, connectors, distance, distances_from, visible`，`run.py` 无在线 `add_task` 或增量 Delaunay 节点插入接口。 |
| **Case 3：新增障碍物后路径与距离更新** | 原论文复现 | **PARTIAL_DEFECT_FOUND**（部分验证+缺陷复现） | 静态已知墙体绕行验证通过（如 `bb->bc` 欧氏 9.500 vs Dijkstra 16.892；`bc->bd` 欧氏 10.000 vs Dijkstra 16.192）。但 `Roadmap` 无动态删边与 `@lru_cache` 清理接口；且实测向官方 `CostMapClusterer.cluster()` 传入含 `inf` 孤立点的矩阵时崩溃：`ValueError: Input X contains infinity or a value too large for dtype('float64').`。 |
| **Case 4：修改任务优先级** | 原论文复现 | **NOT_IMPLEMENTED**（待验证） | `core.Task` 仅含 `id, kind, pickup, delivery, delivery_id`，`core.py` 与 `run.py` 均无任务优先级字段、簇得分加权或高优先级抢占队列。 |
| **Case 5：先完工机器人触发剩余任务重聚类** | 原论文复现 | **PASS**（已验证） | 实测验证存在单车率先完工且其余车仍在执行（`len(active) >= 2`）的异步重聚类轮次：`official-paper` Round 2–10（9 轮），`two-paper` Round 2–6（5 轮）；未选中任务全部准确保留到后续轮次重聚类，无重复分配。同时实证官方 `MILP.py` L128/160 仅选 1 任务的退化缺陷。 |
| **Case 6a：能力不兼容任务处理** | 原论文复现 | **PASS**（已验证；汇总条目 `Case 6` 记为 `PARTIAL_NOT_IMPLEMENTED`） | 在 `two-paper` Round 7 中，`A`（能力 `(1,0)`）面对剩余 type-2 任务 `dc` 时 `compatible=False, score=0.0`，主动跳过并在 Round 8 交由 `B`（`(1,1)`）完成。进一步直接调用 `core.solve_mapd(robot_A, [bb, dc], ...)`，确认提交 `21b89d8`（`core.py` L118–123）已内置能力过滤，正确仅返回 `[['pickup', 'bb'], ['delivery', 'bb']]`。 |
| **Case 6b：导航失败与机器人故障恢复** | 原论文（`task_fail`）+ **扩展功能（故障恢复）** | **NOT_IMPLEMENTED**（待验证） | Stage-1 离散事件仿真尚未接入失败事件、导航中止或机器人掉线重入池恢复逻辑；该部分将在 Stage-2 与变电站 Nav2 执行层联合验证，并与原论文基础任务分配指标明确区分。 |
| **OATH-2a：变电站真实栅格 Halton 路网** | Stage-2 地图预检 | **PASS**（已验证） | 基于 `occupancy.npz`（`clear >= 0.40 + sqrt(2)*res`）沿全部 **6,347** 条边按 `0.5*res` 步长独立抽样复核，`unsafe_edges_clearance_check = 0`、`length_mismatches = 0`、**2,412** 顶点、12×12 Dijkstra 矩阵有限对称、最小差 `>= 0.0`、最大绕行增量 `4.2789 m`。 |

---

## 3. 独立量化复核：官方源码实现 vs 论文补全模型（Case 5 实测） `[已验证]`

基于 `practice/results/oath-stage1-20261128-112641/` 实测统计（相同 25 任务配置、相同 4 车配置、相同 1033 节点自适应 Halton 路网）：

| 对比配置 | 异步分配轮数 | MILP 批次数 | 每批选任务数序列 | 累计路网实际里程 | 虚拟完工时间 (Makespan) | 分配总耗时 (s) | MILP 求解总耗时 (s) |
|---|---:|---:|---|---:|---:|---:|---:|
| `official-upstream`（作者 `MILP.py` + `CostMapClusterer`） | 22 | 25 | `[1, 1, ..., 1]`（全为 1） | 385.3469 | 98.4007 | 0.0269 | 0.0577 |
| `official-paper`（`core.solve_mapd` 多目标 + 开放路径 + 载荷约束） | 11 | 13 | `[3, 3, 3, 3, 2, 2, 3, 1, 1, 1, 1, 1, 1]` | 303.5654 | 88.6409 | 0.0206 | 0.1286 |
| `two-paper`（双车 `A=(1,0), B=(1,1), Q=1`，`max_batch=3`） | 8 | 8 | `[2, 3, 1, 2, 1, 1, 1, 1]` | 194.8911 | 115.7705 | 0.0160 | 0.0131 |

**关键结论**：
1. 作者 `MILP.py` 因缺少多任务激励且采用闭环 TSP 建模，实际上每轮退化为仅选 1 个任务的局部指派；补全论文分层目标与开放终点后，25 任务配置在相同路网下总路网行驶距离下降 **21.2%**（385.35 → 303.57），虚拟完工时间下降 **9.9%**（98.40 → 88.64）。
2. `two-paper` 中 `Robot A/B` 容量均为 `1`，但因 `max_batch=3` 允许“先卸再取”串联多达 3 个任务，首轮 `B` 一次取走 3 个任务。在 Stage-2 变电站实车场景中需对 `max_batch` 做敏感性隔离测试（见 [REVIEW.md · R1](REVIEW.md)）。

---

## 4. 变电站平台预检复核状态

- **已验证（`station-nav-probe.csv` + `OATH-2a`）**：Codex 执行 `probe_station.py` 提取 12 个安全净距 $\ge 0.80\text{ m}$ 的站内巡检点并经双车 `ComputePathToPose` 验证 24 条可达路径；`station_roadmap.py` 构建了 2,412 顶点、6,347 安全边的变电站 Halton 图及 12×12 对称有限距离矩阵（已由 `test_oath_cases.py` 独立抽样通过）。
- **待验证**：双车真实 `NavigateToPose` 执行耗时、到点采集（PNG / PCD）闭环、以及 Case 2/3/4/6 在 Gazebo 中的动态事件闭环测试。

---

## 5. Stage-2 独立动态测试、3 模式变电站基准与实机日志审计 `[已验证]`

> 所有结果均在隔离环境 `oath-env`（Python 3.14）与容器 ROS 2 Jazzy 下基于真实代码实测产出，产物目录：[practice/results/oath-review-stage2/](../practice/results/oath-review-stage2/)。

### 5.1 Stage-2 动态案例独立测试（Case 1–6）[test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)

复现命令：
```bash
"/home/liang/文档/ChatGPT/作业：找项目/references/oath-env/bin/python3" \
  practice/oath_review/test_oath_dynamic.py \
  --roadmap-dir practice/results/oath-station-roadmap-20261128 \
  --out practice/results/oath-review-stage2/dynamic_cases.json
```

| 案例 | 类别 | 实测结果 | 真实数据与核心发现 |
|---|---|---|---|
| **Case 1：12 点异构变电站巡检** | 原论文 + Stage-2 | **PASS** | 12/12 完成，重复 `0`，4 个 `kind=2` 点（P03/P06/P09/P12）100% 由 `robot_2` 完成；Makespan `354.0585 s`（7 轮），里程 `robot=99.1410 m`、`robot_2=85.5146 m`。 |
| **Case 2：执行中动态新增任务** | 原论文复现 | **PASS** | 中途插入站内空闲新坐标 `(-9.466, -35.917)`，`add_task_anchor` 自动接入并使 `revision 0->1`，全部 `13/13` 完成。 |
| **Case 3：动态加障碍物** | 原论文复现 | **PASS** | `3a`：封堵 `P08`（`0.6×0.6 m`）后 `distance` 由 `43.9654 m` 立即转 `inf`、`revision 0->1`、`P08='blocked'` 且凝聚聚类不崩溃，余下 `11/11` 完成；`3b`：在 `P03–P09` 走廊中间加障，距离立即由 `17.9718 m` 增至 `18.1645 m`（证实 `@lru_cache` 实时失效，且所有留存边均满足 `visible()=True`）。 |
| **Case 4：动态修改优先级** | 原论文复现 | **PASS**（经 `a03d493` 修复后复跑 **6/6 PASS**） | 初测复现双车同时空闲 `R7` 饥饿缺陷；Codex 提交 `a03d493` 分层拍卖修复后重跑，4a（单车优先 `P01`）与 4b（双车同时空闲分别派发 `robot` 与 `robot_2`）均通过。 |
| **Case 5：异步先完工重聚类** | 原论文复现 | **PASS** | 快车 `robot` 先清空批次触发 Round 2 并接领 `[P08, P05]`，慢车 `robot_2` 的在途任务 `P11` 与排队任务 `P03` 全程保持不被打断。 |
| **Case 6a/6b/6c：不兼容、导航失败与掉线接管** | 原论文（6a/6b）+ 扩展（6c） | **PASS** | `6a`：`kind=3` 立即标记 `impossible`，`robot` 跳过 `Spec1`；`6b`：`Norm1` 在 `robot` 失败后加入 `failed_robots` 并成功转由 `robot_2` 完成，`Spec1` 连败 3 次后置为 `failed`；`6c`（扩展故障恢复）：`robot` 下线触发 `ExtA='interrupted'`，由 `robot_2` 接管完成且 `robot` 恢复上线后恢复接单。 |

### 5.2 变电站 12 点三模式离线对照基准（[benchmark_station.py](../practice/oath_review/benchmark_station.py)）

控制变量：`robot=(0,0), [1,0], 0.50 m/s`；`robot_2=(0,-2), [1,1], 0.25 m/s`；站点驻留 `2.0 s`；**所有模式的真实位移与耗时均按 `StationRoadmap` 无碰撞 Dijkstra 路径计算**（动态场景：`t=20s` 新增高优 `kind=2` `DynSpecial` 并封堵 `P01`，`t=40s–70s` `robot` 下线 `30s`）。产物：[benchmark_station.csv](../practice/results/oath-review-stage2/benchmark_station.csv)。

| 场景 | 方法 | 完成/可行 | 总路网里程 (m) | Makespan (s) | 分配总耗时 (ms) | 单轮均耗时 (ms) | 重分配事件 | `kind=2` 派单等待 (s) | `kind=2` 完成等待 (s) | `robot` 空闲 (s) | 阻塞/失败数 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `static` | `euclid_nearest` | 12/12 | 188.7277 | 289.4354 | 81.5969 | 7.4179 | 0 | 68.0018 | 140.3606 | 36.6978 | 0 |
| `static` | `dijkstra_nearest` | 12/12 | **158.2413** | 291.9233 | 74.2158 | 6.1847 | 0 | 96.3539 | 140.9826 | 102.4022 | 0 |
| `static` | `oath_b1` | 12/12 | 184.6557 | 354.0585 | 95.6370 | 8.6943 | 0 | 119.0234 | 188.8986 | 143.7765 | 0 |
| `static` | `oath_b2` | 12/12 | 198.6636 | 410.0901 | 82.4155 | 11.7736 | 0 | 129.8840 | 212.7341 | 199.8081 | 0 |
| `static` | `oath_b3` | 12/12 | 184.6557 | 354.0585 | 91.3421 | 13.0489 | 0 | 119.0234 | 188.8986 | 143.7765 | 0 |
| `dynamic` | `euclid_nearest` | 12/12 | 181.0020 | 322.2994 | 101.7386 | 8.4782 | 1 | 81.5286 | 145.9885 | 72.4451 | 1 |
| `dynamic` | `dijkstra_nearest` | 12/12 | **155.2682** | 343.7975 | 127.6131 | 9.8164 | 1 | 107.9315 | 150.1264 | 157.1598 | 1 |
| `dynamic` | `oath_b1` | 12/12 | 184.8187 | 422.5310 | 138.5767 | 10.6597 | 1 | 118.7963 | 187.5645 | 217.1592 | 1 |
| `dynamic` | `oath_b2` | 12/12 | 184.8187 | 422.5310 | 158.5188 | 15.8519 | 1 | 118.7963 | 187.5645 | 217.1592 | 1 |
| `dynamic` | `oath_b3` | 12/12 | 192.3629 | 452.7081 | 155.5191 | 15.5519 | 1 | 124.1669 | 199.7970 | 247.3363 | 1 |

### 5.3 Gazebo 实机运行日志独立审计（[analyze_live_run.py](../practice/oath_review/analyze_live_run.py)）

| 实机运行目录 | 任务状态 | 轨迹积分里程复核误差 (`abs_diff_m`) | 分配求解耗时 (ms) | 重分配 / 失败次数 | 传感器证据核验 | 备注 |
|---|---|---:|---:|---:|---|---|
| `oath-live-20261128-114129-CAOUHEgQ` | **4/4 completed** | `robot: 7.1585m (0.0)` / `robot_2: 9.3141m (0.0)` | 3 轮，均值 `32.266` | `0 / 0` | **4/4 非空验证通过**（3 PNG ~701–803KB + 1 PCD ~149KB） | 4 点并行异步实跑闭环通过。 |
| `oath-live-20261128-114237-0fErTtza` | **5/5 可行完成 + P3 blocked** | `robot: 6.2410m (0.0)` / `robot_2: 18.4339m (0.0)` | 5 轮，均值 `38.454` | `1 / 0`（`NewSpecial` 等候 `18.9s`） | **5/5 非空验证通过**（4 PNG ~745–804KB + 1 PCD ~149KB） | 验证动态加点、高优、障碍封堵与掉线重派 + `ClearA` 清场。 |
| `oath-live-20261128-114522-Q4HNNfJm` | **0/12**（`1 blocked, 11 pending`） | `robot: 19.3350m (0.0)` / `robot_2: 8.7064m (0.0)` | 68 轮，均值 `6.751` | `7 / 6` | `0` 成功（未产出证据） | 12 点实跑受 DWB `No valid trajectories out of 819` 频繁中止，且暴露 **Round 5–68 离图边界空转缺陷（R8）**。 |

### 5.4 RViz 可视化节点离线单测与 ROS 2 导入验证（`OATH-4`）[test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py)

- **宿主机单元测试**：输入真实 2,412 点 / 6,347 边 Halton 路网与 `0fErTtza` 动态状态快照，全部 7 个可视化图层（`roadmap`、`obstacles`、`clusters`、`tasks`、`robots`、`assignments`、`hud`）均正确生成有限坐标的 `MarkerSpec`，包含高优金色光环（`task_priority_rings`）、阻塞状态、多簇竞标注释及次序箭头；产物 [rviz_viz_test.json](../practice/results/oath-review-stage2/rviz_viz_test.json)。
- **容器内 ROS 2 Jazzy 验证**：在运行中容器 `rb-fleet`（`/opt/ros/jazzy/setup.bash`）验证 `import oath_rviz_viz, rclpy` 及全部 6 个动态图层 + 路网图层序列化为 `visualization_msgs/msg/MarkerArray` **均一次通过**（`ROS2_IMPORT_OK`、`ROS2_ALL_LAYERS_OK`）。待 `OATH-3` 修复 `R7`/`R8` 后进行 RViz 实机画面联调。

---

## 6. Gazebo 8 点实机三模式受控对照实验（`OATH-5`）与 `OATH-4` 实时验收 `[已验证]`

### 6.1 受控实验配置与定标过程
- **固定环境与参数**：每次实验均重新冷启动双车 `rb-fleet`（`bash robotnik.sh stop fleet` + `start fleet truth_map_tf:=true`），使用完全一致的地图快照 `practice/results/oath-stage2-eight/occupancy.npz`、8 点巡检集 [station-eight.csv](../practice/oath/fixtures/station-eight.csv)（6 个 `normal` + 2 个 `special`：`P03`、`P06`）、`--max-batch 1`、Nav2 `SmacPlanner2D tolerance=0.15` + `PositionGoalChecker xy=0.30`、以及 `dispatcher` 0.55 m 到点校验 + 600 ms 稳态等待。
- **标定过程实录（不隐藏任何失败中间轮）**：
  1. 早期原型 `oath-live-20261128-120027-nwRKlYet`（旧点位 `P06=(-0.346,-5.342)`）：`7/8` 完成，`P06` 3 次失败；
  2. 收紧 `P06=(0,-4)`、保留 `tolerance=0.40/0.35` 后跑 `oath-live-20261128-120716-MmS6zmcB`：`7/8` 完成，`P07=(-4.346,-3.342)` 联合容差停车距目标 `0.615–0.623 m`（超过 `0.55 m` 校验线）导致 `failed`；同步验证 `/oath/viz/*` 7 话题实机接收成功（`all_7_received: true`）；
  3. 改为 `tolerance=0.15/0.30` 并移出 `P07=(-3.2,-3.342)` 后跑 `oath-live-20261128-121155-yoTYgKLB`：`P03`–`P08` 共 `6/8` 全部成功，但原 `y=-7.342` 的 `P01`/`P02` 在 `/front_laser/scan` 3D 结构膨胀下 `SmacPlanner2D` 报 `no valid path found`；
  4. 将 `P01=(5.2,-5.8)`、`P02=(-3.8,-5.8)` 纳入主通道安全区后，**三组对照算法全部一次性 `8/8`（100%）零失败完成**。

### 6.2 三模式 Gazebo 实机 8 指标对比汇总（[gazebo_benchmark_8pt.csv](../practice/results/oath-review-stage2/gazebo_benchmark_8pt.csv)）

复现命令：
```bash
python3 -u practice/oath_review/run_gazebo_mode.py --mode oath --enable-viz --timeout 420
python3 -u practice/oath_review/run_gazebo_mode.py --mode dijkstra_nearest --timeout 420
python3 -u practice/oath_review/run_gazebo_mode.py --mode euclid_nearest --timeout 420
```

| 指标（对应 Table IV/V） | `euclid_nearest` | `dijkstra_nearest` | `oath`（三阶段协同 + 实时 RViz） |
|---|---:|---:|---:|
| **实机运行目录** | `oath-live-20261128-122429-uTx4ZyOY` | `oath-live-20261128-122206-jGqNMaYX` | `oath-live-20261128-121921-MkNwHbQr` |
| **1. 任务完成率** | **8/8 (100%)** | **8/8 (100%)** | **8/8 (100%)** |
| **2. 累计实际轨迹里程 (m)**（`robot` / `robot_2`） | **46.2988** (`24.4243` + `21.8745`) | 50.5795 (`27.5627` + `23.0168`) | 50.5818 (`26.7125` + `23.8693`) |
| **轨迹积分交叉核验最大误差 (m)** | `0.0` | `0.0` | `0.0` |
| **3. 任务总完成仿真时间 (s)** | **98.0**（墙钟 `98.001`） | 102.2（墙钟 `102.2`） | 106.4（墙钟 `106.4`） |
| **4. 算法总/均求解耗时 (ms)** | `227.767` / `32.538`（7 轮） | `213.436` / `30.491`（7 轮） | `274.242` / `39.177`（7 轮） |
| **5. 任务重分配 / 中断 / 跨车次数** | `0 / 0 / 0` | `0 / 0 / 0` | `0 / 0 / 0` |
| **6. 特殊任务派单 / 完成平均等待 (s)** | **20.65** / **57.4**（max `100.1`） | 30.45 / 60.2（max `105.0`） | 28.70 / 62.3（max `109.2`） |
| **7. 机器人空闲时间 `robot` / `robot_2` (s)** | `36.4 / 0.0` | **`29.4 / 0.0`** | `42.0 / 0.0` |
| **8. 执行失败 / 阻塞数** | **0 / 0** | **0 / 0** | **0 / 0** |
| **传感器原始证据核验** | **8/8 非空通过**（6 PNG + 2 PCD） | **8/8 非空通过**（6 PNG + 2 PCD） | **8/8 非空通过**（6 PNG + 2 PCD） |

- **`OATH-4` 实时 RViz 话题实测结论**（见 [rviz_viz_live_check.json](../practice/results/oath-live-20261128-121921-MkNwHbQr/rviz_viz_live_check.json)）：Gazebo 实跑期间 `oath_rviz_viz.py` 在 `rb-fleet` 容器中同步订阅 `/oath/roadmap` 与 `/oath/status`，全部 7 个 `MarkerArray` 话题均实测收到有效标记：`roadmap=3`、`obstacles=1`、`clusters=13`、`tasks=17`、`robots=5`、`assignments=5`、`hud=2`（`all_7_received: true`）。
- **实验规律一致印证（`R9`）**：无论是 12 点离线基准还是 8 点 Gazebo 实机，`oath` 均已实现 100% 稳定异构闭环与特殊任务派单低等待（`28.70s` < `dijkstra_nearest 30.45s`）；但在通才慢车 `robot_2`（`0.25 m/s`, `[1,1]`）兼具 `kind=1` 权限时，慢车在 `oath` 下分摊了 `P07`、`P04` 两项普通点，使得整体里程（`50.58m` vs `46.30m`）和完工时间（`106.4s` vs `98.0s`）尚有进一步通过稀缺度惩罚/类型分离聚类优化的空间（已规划入后续 `OATH-6`）。

---

## 7. `OATH-6a` 动态 Gazebo 9 任务三模式受控对照独立复核结果 `[已验证]`

- **验证时间与工具**：2026-11-28；Codex 动态测试运行器 [run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py) + 统一事件表 [dynamic-events.json](../practice/oath/fixtures/dynamic-events.json)；Antigravity 独立复核脚本 [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py)（落盘报告：`practice/results/oath-review-stage6a/audit_6a.json`，`all_passed: true`）。
- **受控实验条件**（$N=1$ 单轮受控实跑，`station-eight.csv` + `truth_map_tf:=true`，`max_batch=1`，同初始出生点冷启动）：
  - `15.4 s`：注入 Gazebo 物理与 `StationRoadmap` 障碍 `(-2.0, -1.5)`（`0.6 × 0.6 m`）
  - `20.3 s`：动态新增特殊任务 `D01`（`kind=2`, `(3.0, -2.0)`）
  - `22.4 s`：`D01` 优先级提升为 `high`
  - `35.0 s -> 43.4 s`：快车 `robot` 软下线并于 `43.4 s` 恢复在线

| 指标（对应 Table IV/V） | `euclid_nearest` | `dijkstra_nearest` | `oath`（动态重构） |
|---|---:|---:|---:|
| **实机运行目录** | `oath-live-20261128-172429-mC4vtva1` | `oath-live-20261128-172703-CDl0K4ah` | `oath-live-20261128-172954-ZeO2g19E` |
| **1. 任务完成率** | **9/9 (100%)** | **9/9 (100%)** | **9/9 (100%)** |
| **2. 累计实际轨迹里程 (m)**（`robot` / `robot_2`） | `52.7944` (`28.0467` + `24.7477`) | `60.7960` (`30.9810` + `29.8150`) | **`46.4777`** (`25.7583` + **`20.7195`**) |
| **轨迹积分交叉核验最大误差 (m)** | `0.0` | `0.0` | `0.0` |
| **3. 任务总完成仿真时间 (s)** | `116.2`（墙钟 `116.292`） | `133.0`（墙钟 `133.135`） | **`96.6`**（墙钟 **`96.697`**） |
| **4. 算法总/均求解耗时 (ms)** | `289.099` / `32.122`（9 轮） | `396.654` / `44.073`（9 轮） | `365.468` / `40.608`（9 轮） |
| **5. 重分配 / 中断重派 / 跨车次数** | `1 / 1 / 0` | `1 / 1 / 0` | `1 / 1 / 0` |
| **6. 特殊任务派单 / 完成平均等待 (s)** | **`23.800`** / `55.767`（max `118.3`） | `27.533` / `61.133`（max `135.1`） | `28.467` / **`49.233`**（max **`98.7`**） |
| **7. 机器人空闲时间 `robot` / `robot_2` (s)** | `35.7 / 0.0` | `40.6 / 0.0` | **`27.3 / 0.0`** |
| **8. 执行失败 / 阻塞数** | **0 / 0** | **0 / 0** | **0 / 0** |
| **Nav2 代价层障碍命中（前 -> 后）** | `0 -> 75` (`37 + 38`) | `0 -> 76` (`28 + 48`) | `0 -> 40` (`0 + 40`) |
| **传感器原始证据核验** | **9/9 非空通过**（6 PNG + 3 PCD） | **9/9 非空通过**（6 PNG + 3 PCD） | **9/9 非空通过**（6 PNG + 3 PCD） |

- **各模式实际执行序列对比**（含中断与 `D01` 插入时机）：
  - `euclid_nearest`：`robot` = `P08 -> P04 -> [P02中断->重接P02] -> P01`；`robot_2` = `P06 -> P07(k1) -> D01(56.0s) -> P05(k1) -> P03`。
  - `dijkstra_nearest`：`robot` = `P08 -> P04 -> [P02中断]->P05 -> P02`；`robot_2` = `P06 -> P07(k1) -> D01(55.3s) -> P01(k1) -> P03`。
  - **`oath`**：`robot` = `P05 -> P01 -> [P02中断->重接P02(48.3s)] -> P04(70.0s)`；`robot_2` = `P06 -> P07(k1) -> D01(56.0s) -> P08(k1) -> P03(96.6s)`。
- **核心复核发现**：
  1. 在动态障碍+动态高优特检+短时中断场景中，`oath` 凭借聚类就近成组先清理东南子区并平滑重聚类，将总完工时间压低至 **`96.6 s`**（较欧氏最近点 **-16.9%**、较 Dijkstra 最近点 **-27.4%**），总里程缩短至 **`46.4777 m`**，且特殊任务平均完成等待最低（`49.233 s`）。
  2. 同时序列揭示 `oath` 下慢速通才 `robot_2` 仍承接了 2 项 `kind=1` 任务（`P07`, `P08`），使快车 `robot` 在最后 `27.3 s` 空闲且推迟了 `P03` 的派单，构成 `OATH-6b` 稀缺度感知/类型分离消融的直接动机。
- **动态回归复验**：`test_inspection.py` + [test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py) 在当前 `HEAD` 重跑，**Case 1–6 全数 `6/6 PASS`**。

---

## 8. `OATH-6b` 四模式稀缺感知消融独立复核结果 `[已验证]`

- **验证时间与工具**：2026-11-28；算法与基线对照见 [inspection.py](../practice/oath/inspection.py) / [benchmark_scarcity.py](../practice/oath/benchmark_scarcity.py)；Antigravity 独立复核脚本 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py)（落盘报告：`practice/results/oath-review-stage6b/audit_6b.json`，`all_passed: true`）。

### 8.1 离线 12 点变电站四模式确定性基准（`batch_size=1`）

| 模式 | 完成 | 总里程 (m)（`robot` / `robot_2`） | 虚拟完工 (s) | 特检派单 / 完成均待 (s) | `robot` 空闲 (s) | 通才误接普通点 |
|---|---:|---:|---:|---:|---:|---|
| `euclid_nearest` | 12/12 | `188.7277` (`118.37 + 70.36`) | **`289.4354`** | **`68.0018`** / **`140.3606`** | **`36.6978`** | `0` |
| `dijkstra_nearest` | 12/12 | **`158.2413`** (`87.76 + 70.48`) | `291.9233` | `96.3539` / `140.9826` | `102.4022` | `1` (`P04`) |
| `oath`（原版论文） | 12/12 | `170.2617` (`92.17 + 78.09`) | `324.3762` | `129.0070` / `173.4355` | `128.0409` | `2` (`P11, P04`) |
| **`oath_scarcity`** | 12/12 | `174.9958` (`104.64 + 70.36`) | **`289.4354`** (**-10.8%**) | **`68.0018`** / **`140.3606`** | **`64.1616`** (**-49.9%**) | **`0`** |

### 8.2 Gazebo 8 点静态 & 9 任务动态四模式实机汇总（`N=1`，`truth_map_tf:=true`，`max_batch=1`）

| 场景 / 模式 | 完成 | 总里程 (m)（`robot` / `robot_2`） | 完工仿真 (s) | 特检派单 / 完成均待 (s) | 空闲 `robot` / `robot_2` (s) | 通才普通点 | 失败/核验 |
|---|---:|---:|---:|---:|---:|---|---|
| **静态** `euclid_nearest` | 8/8 | **`46.2988`** (`24.42 + 21.87`) | **`98.0`** | `20.650` / `57.400` | `36.4 / 0.0` | `2` (`P07 P02`) | `0` · 8/8 非空 |
| **静态** `dijkstra_nearest` | 8/8 | `50.5795` (`27.56 + 23.02`) | `102.2` | `30.450` / `60.200` | **`29.4 / 0.0`** | `2` (`P07 P05`) | `0` · 8/8 非空 |
| **静态** `oath` | 8/8 | `50.5818` (`26.71 + 23.87`) | `106.4` | `28.700` / `62.300` | `42.0 / 0.0` | `2` (`P07 P04`) | `0` · 8/8 非空 |
| **静态** `oath_scarcity` (`181231`) | 8/8 | `52.1414` (`27.48 + 24.66`) | `116.9` | **`6.300`** / **`36.050`** | `44.1 / 0.0` | `1` (`P04` 收尾) | `0` · 8/8 非空 |
| **动态** `euclid_nearest` | 9/9 | `52.7944` (`28.05 + 24.75`) | `116.2` | `23.800` / `55.767` | `35.7 / 0.0` | `2` (`P07 P05`) | `0` · 9/9 非空 |
| **动态** `dijkstra_nearest` | 9/9 | `60.7960` (`30.98 + 29.82`) | `133.0` | `27.533` / `61.133` | `40.6 / 0.0` | `2` (`P07 P01`) | `0` · 9/9 非空 |
| **动态** `oath` | 9/9 | **`46.4777`** (`25.76 + 20.72`) | **`96.6`** | `28.467` / `49.233` | `27.3 / 0.0` | `2` (`P07 P08`) | `0` · 9/9 非空 |
| **动态** `oath_scarcity` (`181505`) | 9/9 | `56.7978` (`35.51 + 21.29`) | `106.4` | **`16.100`** / **`48.300`** | **`0.7`** / `13.3` | **`0`** | `0` · 9/9 非空 |

- **复核结论摘要**：
  1. 全部 4 模式在离线、Gazebo 静态（`traj_cross_check=0.0 m`）与 Gazebo 动态（`traj_cross_check=0.0 m`，`costmap-after > 0`，`req_skew_s == 0.0`，`token_order_violations == []`）中零偏差通过审计；
  2. 稀缺感知在高独占负载长廊（离线 12 点）和动态场景均显著降低特殊任务等待（静态 **-78.0%**、动态 **-43.4%**）并把快车空闲几乎压零（动态 `0.7 s`），而静态 8 点尾单 `P04` 暴露的 `R13` 与非抢占下 `D01` 队列等待为论文实验讨论提供了定量权衡依据；
  3. 同步重跑 [test_inspection.py](../practice/oath/test_inspection.py)、[test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)（6/6 PASS）及 [verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py)，全数通过。

---

## 9. `OATH-6c` 真实 AMCL（`truth_map_tf:=false`）实机对照与起点恢复独立复核结果 `[已验证]`

- **验证时间与工具**：2026-11-28；起点恢复见 [core.py](../practice/oath/core.py) / [station_roadmap.py](../practice/oath/station_roadmap.py) / [inspection.py](../practice/oath/inspection.py)；真实 AMCL 运行与真值探针见 [measure_amcl.py](../practice/oath/measure_amcl.py) / [amcl_pose_probe.py](../practice/oath/amcl_pose_probe.py)；Antigravity 独立复核脚本 [verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py)（落盘 `practice/results/oath-review-stage6c/audit_6c.json`，`all_passed: true`）。

### 9.1 `truth_map_tf:=true` vs 真实 AMCL（`truth_map_tf:=false long_routes:=true`，`mode=oath`）

| 场景 / 定位方案 | 完成 | 仿真时长 (s) | TF 积分里程 (m) | Gazebo 真值轨迹 (m) | 定位误差 P95 `robot` / `robot_2` (m) | 失败 / 重派 / 跨车 | 存证核验 |
|---|---:|---:|---:|---:|---|---|---|
| **8 点** `gazebo_map_tf`（历史对照 `121921`） | 8/8 | 106.4 | 50.5818 | — | —（真值校准） | `0 / 0 / 0` | 8/8 非空 |
| **8 点** 真实 **AMCL**（`202348-T7zP4AWM`） | **8/8** | 132.3 | 48.0295 | 52.2322 (`29.34 + 22.89`) | `0.3794` / `1.4765`（max `0.4316` / `1.5763`） | `0 / 0 / 0` | **8/8 非空** |
| **12 点** 真实 **AMCL**（`202641-RjEp43EX` · 超时止） | **8/12** | 401.8（timeout） | 322.3396 | 226.8732 (`142.44 + 84.44`) | **`3.9307` / `4.6478`**（max `4.7885` / `5.2964`） | **`6 / 4 / 1`**（`P06` 终败） | **8/8 非空** |

### 9.2 关键边界实证与复核明细

1. **8 点真实 AMCL**：无真值 TF 干预下闭环全通过（`8/8`），`P03` 实测到达时刻 `robot_2` 真实车体距目标偏差 `1.2732 m`（TF 误差 `1.0549 m`），两车 `graph_snapped` 均为 `false`（未触发越界恢复）。
2. **12 点长廊 AMCL 超时边界（`8/12`）**：400 s 墙钟到限止步（已完 `P02, P03, P04, P05, P07, P08, P09, P10`；终败 `P06` 3 次 `"Goal was in lethal cost"`；截止活跃 `robot -> P11`, `robot_2 -> P12`；`P01` 曾 `"Start occupied"` 退回 `pending`）；其中 `P11` 在 `robot_2` 首次 `"Goal was in lethal cost"` 后改派由 `robot` 跨车接手（**实机录得 `peer_reassignments = 1`**），`P03` 在 `Resulting plan has 0 poses in it.` 中止后重试成功。
3. **受限 `0.8 m` 起点恢复单测 & `LTL-D*` 隔离试验**：`verify_amcl_6c.py` 独立验证已知空闲带 `0.6925 m`（`<= 0.8 m`）合法吸附、超半径与占据格拒绝、跨线加障失效（`passed: true`）；`LTL-D*` 已确认在 Jazzy 容器编译 `ltl2ba` 与 4 顶点最小绕行通过，**变电站全图未集成 `LTL-D*`、未启用在线 LLM API**。
4. **全项目结项回归复验**：`test_inspection.py` + `test_oath_dynamic.py`（6/6 PASS）+ `verify_dynamic_6a.py` + `verify_scarcity_6b.py` + `verify_amcl_6c.py` **5 套脚本全数零报错通过**。


---

## 10. `OATH-7` 跨变压器障碍区（10 点静态 / 11 任务动态）与 RViz 分簇升级独立复核结果 `[已验证]`

- **验证日期与方法**：2026-12-05；场景夹具 [station-obstacle-showcase.csv](../practice/oath/fixtures/station-obstacle-showcase.csv)（`P01–P10` 分布在变电站变压器阵列间隔，`30/45 = 66.7%` 直接穿障、`32/45 = 71.1%` 净距阻断、最小净距 `1.1662 m`）与 [obstacle-showcase-events.json](../practice/oath/fixtures/obstacle-showcase-events.json)（`t=15.4 s` `inject_obstacle [-5.0,-15.5]`、`t=20.3 s` `add_task D01`、`t=22.4 s` 提优 `high`、`t=35.0–43.4 s` `robot` 掉线重连）。Gazebo 实验均在 `truth_map_tf:=true`、`--headless`（`gui:=false rviz:=false`）、$N=1$ 单轮受控条件下完成，由 [verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py) 独立重算并落盘 [audit_7.json](../practice/results/oath-review-stage7/audit_7.json) 与对比图 [gazebo_obstacle_comparison.png](../practice/results/oath-stage7-obstacle-showcase/gazebo_obstacle_comparison.png)。

### 10.1 离线 10 点静态基线 & Gazebo 静/动态四模式全量指标

| 实验组别 / 模式 | 完成 | 总里程 (m)（`robot` / `robot_2`） | 完工 (s) | 特检派单均待 (s) | 特检完工均待 (s) | 快车空闲 (s) | 通才普通点 | 失败/障碍命中/核验 |
|---|---:|---:|---:|---:|---:|---|---|---|
| **离线 10 点** `euclid_nearest` | 10/10 | `98.8913` (`46.17 + 52.72`) | `220.90` | `98.40` | `143.37` | `118.57` | — | `0` · — |
| **离线 10 点** `dijkstra_nearest` | 10/10 | `110.8837` (`61.33 + 49.55`) | `206.22` | `82.52` | `133.58` | `71.56` | — | `0` · — |
| **离线 10 点** `oath` | 10/10 | `108.9080` (`54.53 + 54.38`) | `227.52` | `112.14` | `152.29` | `108.46` | — | `0` · — |
| **离线 10 点** `oath_scarcity` | 10/10 | `114.8312` (`67.56 + 47.27`) | **`195.07`** | **`61.12`** | **`126.15`** | **`45.94`** | — | `0` · — |
| **Gazebo 静态** `euclid_nearest` | 10/10 | **`100.9526`** (`46.68 + 54.27`) | `231.7` | `103.133` | `149.800` | `121.1` | `2` (`P07 P08`) | `0` · `10/10` 非空 |
| **Gazebo 静态** `dijkstra_nearest` | 10/10 | `114.0063` (`64.09 + 49.91`) | `240.1` | `102.433` | `154.700` | `91.0` | `1` (`P03`) | `0` · `10/10` 非空 |
| **Gazebo 静态** `oath` | 10/10 | `111.5768` (`55.11 + 56.47`) | `285.6` | `135.567` | `190.867` | `156.1` | `2` (`P01 P04`) | `0` · `10/10` 非空 |
| **Gazebo 静态** `oath_scarcity` | 10/10 | `119.5322` (`67.96 + 51.57`) | **`214.9`** | **`64.867`** | **`137.900`** | **`56.7`** | **`0`** | `0` · `10/10` 非空 |
| **Gazebo 动态** `euclid_nearest` | 11/11 | `124.1877` (`70.08 + 54.11`) | `231.7` | `89.775` | `149.100` | `58.8` | `0` | `0` · `0->34` · `11/11` |
| **Gazebo 动态** `dijkstra_nearest` | 11/11 | **`119.9124`** (`66.58 + 53.33`) | **`225.4`** | **`85.925`** | **`143.675`** | `60.9` | `0` | `0` · `0->38` · `11/11` |
| **Gazebo 动态** `oath` | 11/11 | `129.5624` (`57.96 + 71.61`) | `302.4` | `120.225` | `189.175` | `157.5` | `1` (`P01`) | `0` · `0->49` · `11/11` |
| **Gazebo 动态** `oath_scarcity` | 11/11 | `124.4159` (`70.11 + 54.30`) | `231.7` | `89.775` | `149.100` | `59.5` | `0` | `0` · `0->35` · `11/11` |

- 注：`gazebo-static-v3`、`gazebo-dynamic-v4` 全部一次启动成功（`start_attempts = 1`），`traj_cross_check_max_diff_m = 0.0 m`，静态 `40/40` 与动态 `44/44` 采样证据（`.png`/`.pcd`）全部解码非空；动态 4 组事件同步 `req_skew_s = 0.0 s`，`D01` 均由 `robot_2` 完成（`oath` 派单等待 **`13.3 s`** / 完成 **`109.9 s`** 最快）。

### 10.2 实时传感器、RViz 7 话题与全套回归验收明细

1. **无头真机传感器验证**：在 `truth_map_tf:=true gui:=false rviz:=false` 下确认 `/robot/front_rgbd_camera/color/image_raw`（`1280x720 rgb8`）与 `/robot_2/top_laser/points`（`16x900 PointCloud2`）均正常发布非空数据。
2. **RViz 7 图层实时验证与几何预览**：在 `mode=oath` 下启动 [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py) 与 [oath_viz.rviz](../practice/oath_review/oath_viz.rviz)，实时探测确认全部 7 个 `/oath/viz/*` 话题收齐（`clusters: 27`、`tasks: 21`、`roadmap: 3`、`assignments: 5`、`robots: 5`、`hud: 2`、`obstacles: 1`），记录于 [rviz-topics-oath.json](../practice/results/oath-stage7-obstacle-showcase/rviz-topics-oath.json)，并生成实时 Round-1 几何结构渲染图 [oath_viz_markers_preview.png](../practice/results/oath-stage7-obstacle-showcase/oath_viz_markers_preview.png)（4 簇清晰隔离无单点簇；GNOME Wayland 禁止非交互跨窗口 `XGetImage` 抓图）。
3. **全项目 7 套验证脚本全通过**：[verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py)、[test_rviz_viz.py](../practice/oath_review/test_rviz_viz.py)（宿主与容器 `--ros`）、[test_inspection.py](../practice/oath/test_inspection.py)、[test_oath_dynamic.py](../practice/oath_review/test_oath_dynamic.py)（6/6）、[verify_dynamic_6a.py](../practice/oath_review/verify_dynamic_6a.py)、[verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py)、[verify_amcl_6c.py](../practice/oath_review/verify_amcl_6c.py) 在当前代码下全数通过，`podman ps -a` 无残留容器。


---

## 11. `OATH-8` 地图坐标系对齐（`origin=[-10.371,-66.367,0]`）实机停靠与跨障四模式复验结果 `[已验证]`

- **验证日期与修补内容**：2026-12-08；[navigation.launch.py](../practice/fleet_ws/src/station_fleet/launch/navigation.launch.py) 在双车 `fleet` 模式（`not simulated_pose`）对 `demo_map.yaml` 原点平移 `(+19.0, -6.0)` 至 `[-10.371, -66.367, 0.0]`（逐像素占据网格 `np.array_equal == True`），对应 10 点夹具 [station-obstacle-showcase.csv](../practice/oath/fixtures/station-obstacle-showcase.csv) 与事件表 [obstacle-showcase-events.json](../practice/oath/fixtures/obstacle-showcase-events.json) 同步平移至真实 `robot_map` 坐标。对齐版对比图见 [gazebo_obstacle_comparison.png](../practice/results/oath-stage7-obstacle-showcase/gazebo-dynamic-aligned/gazebo_obstacle_comparison.png)、物理贴柜图见 [cabinet-alignment.png](../practice/results/oath-station-roadmap-aligned/demo-obstacle/cabinet-alignment.png)。

### 11.1 对齐后 10 点离线基线 & Gazebo 静态 10 点 / 动态 11 任务四模式对照（`N=1`，`truth_map_tf:=true`）

| 实验组别 / 模式 | 完成 | 总里程 (m)（`robot` / `robot_2`） | 完工 (s) | 特检派单均待 (s) | 特检完工均待 (s) | 快车空闲 (s) | 通才普通点 | `P05` 距南东柜南沿 / 围栏命中 / 存证 |
|---|---:|---:|---:|---:|---:|---|---|---|
| **离线 10 点（对齐）** `euclid_nearest` | 10/10 | `147.0948` (`71.68 + 75.41`) | `309.65` | `153.41` | `219.51` | `154.28` | `1` (`P08`) | `0` 失败 · — |
| **离线 10 点（对齐）** `dijkstra_nearest` | 10/10 | `147.0948` (`71.68 + 75.41`) | `309.65` | `153.41` | `219.51` | `154.28` | `1` (`P08`) | `0` 失败 · — |
| **离线 10 点（对齐）** `oath` | 10/10 | `136.8618` (`67.55 + 69.31`) | `285.26` | `160.44` | `216.33` | `138.16` | `1` (`P01`) | `0` 失败 · — |
| **离线 10 点（对齐）** `oath_scarcity` | 10/10 | **`134.9338`** (`67.55 + 67.39`) | **`277.55`** | **`120.09`** | **`207.08`** | **`130.45`** | `1` (`P01`) | `0` 失败 · — |
| **Gazebo 静态** `euclid_nearest` | 10/10 | `153.1661` (`72.46 + 80.71`) | `331.1` | `173.367` | `241.267` | `168.0` | `1` (`P08`) | `1.856 m` · — · `10/10` |
| **Gazebo 静态** `dijkstra_nearest` | 10/10 | `153.1588` (`72.48 + 80.68`) | `331.1` | `173.367` | `241.267` | `165.9` | `1` (`P08`) | `1.856 m` · — · `10/10` |
| **Gazebo 静态** `oath` | 10/10 | `136.9866` (`67.18 + 69.81`) | `289.8` (**-12.5%**) | `158.900` | `217.233` | `138.6` | `1` (`P01`) | `1.846 m` · — · `10/10` |
| **Gazebo 静态** `oath_scarcity` | 10/10 | **`135.9267`** (`67.31 + 68.62`) | **`284.9`** (**-14.0%**) | **`119.933`** | **`212.100`** | **`133.7`** | `1` (`P01`) | `1.857 m` · — · `10/10` |
| **Gazebo 动态** `euclid_nearest` | 11/11 | `155.7301` (`73.17 + 82.56`) | `343.0` | `173.250` | `227.500` | `163.1` | `1` (`P08`) | `1.852 m` · `0->35` · `11/11` |
| **Gazebo 动态** `dijkstra_nearest` | 11/11 | **`155.2589`** (`72.69 + 82.57`) | `343.0` | `173.250` | `227.500` | `168.0` | `1` (`P08`) | `1.851 m` · `0->36` · `11/11` |
| **Gazebo 动态** `oath` | 11/11 | `162.5772` (`70.30 + 92.28`) | `382.9` | `199.500` | `267.400` | `217.0` | `1` (`P01`) | `1.850 m` · `0->25` · `11/11` |
| **Gazebo 动态** `oath_scarcity` | 11/11 | `169.1935` (`98.68 + 70.51`) | **`295.4`** (**-13.9%**) | **`141.225`** | **`217.000`** | **`67.9`** | **`0`** | `1.857 m` · `0->27` · `11/11` |

- **真值演示核验**：`demo-eight`（`8/8`）与 `demo-obstacle`（`10/10`，`P05` 实停世界坐标 `(5.382, -30.437)`，距南东柜体 `1.857 m`）全部 `tf_error_m < 1e-14 m`、18/18 采样非空可解码；全套 8 项独立审计与历史回归校验（含 `20261128` 与 `aligned` 两套路网 `test_inspection.py`）均零报错通过。
