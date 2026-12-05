# OATH 变电站双车协同巡检——六周循序渐进导师汇报与现场演示方案

> 本手册专为**分 6 周向导师汇报研发进展、展示思考深度与现场操作演示**设计。所有实验结论、数据与代码路径均严格对齐仓库已核验档案（参见 [OATH工程复核与改进建议.md](OATH工程复核与改进建议.md)、[TEST_RESULTS.md](TEST_RESULTS.md) 与 [OATH复现结项报告.md](OATH复现结项报告.md)），并已配套在 `OATH-7`（交接 #012）升级障碍设备区 10 点展示场景与 RViz 直观分簇图层。

---

## 一、整体汇报故事线（为什么拆成 6 周最有说服力？）

| 周次 | 汇报核心主题 | 老师最想看到的亮点（工作量 + 思考深度） | 核心支撑证据 |
|---|---|---|---|
| **第 1 周** | **论文精读、源码审计与标准 25 任务离线复现** | 读懂三阶段数学模型，发现并修补作者源码公开版本与论文公式之间的差异，25/25 精确对齐 | `OATH-1` · [OATH_PAPER_ANALYSIS.md](OATH_PAPER_ANALYSIS.md) |
| **第 2 周** | **变电站地图建模、Adaptive Halton 验证与障碍场景构造** | 从真实栅格提取变电站图（2412 顶点 / 6347 边）；发现并验证“近障采样加密 4.32 倍”；**主动指出开阔广场测不出绕障优势，专门构造跨变压器 10 点障碍集** | `OATH-2a` / `OATH-7a` · [station_roadmap.py](../practice/oath/station_roadmap.py) |
| **第 3 周** | **ROS 2 / Gazebo 双车异构闭环集成 + RViz 分层可视化** | 在 Robotnik 双车 + Nav2 跑通端到端巡检并实盘存证照片/点云；自主修复小点数分簇可视化圆圈过大问题，做出 7 图层 RViz 指挥大屏 | `OATH-3` / `OATH-4` / `OATH-7b` · [oath_rviz_viz.py](../practice/oath_review/oath_rviz_viz.py) |
| **第 4 周** | **动态突发干扰实机对照（凸显 OATH 核心优越性）** | 在静态与“抛路障 + 插高优特检 + 机器人掉线恢复”动态工况下对比欧氏最近、图距最近与 OATH，用真实数据解释为何突发环境下 OATH 全面胜出 | `OATH-6a` / `OATH-7a` · [gazebo_dynamic_comparison.png](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_comparison.png) |
| **第 5 周** | **发现慢速特种车瓶颈并提出稀缺能力保护消融（论文创新点）** | 从第 2～4 周实验中总结出“全能慢车抢普通单导致快车空等”规律（`R9`），提出按类型分簇 + 稀缺惩罚（`oath_scarcity`）与自动兜底退避，并用静/动态反例剖析工程权衡 | `OATH-6b` · [scarcity_gazebo_tradeoffs.png](../practice/results/oath-stage6b-20261128/scarcity_gazebo_tradeoffs.png) |
| **第 6 周** | **真实 AMCL 定位压测、越界恢复与论文边界收官** | 关掉理想真值参考、切回真实激光 AMCL 实跑 8 点与 54 m 12 点长廊；定位 4 米漂移与跨车接手边界；补齐 `0.8 m` 有界离图恢复、明确 `LTL-D*`/LLM/定向复核下一步方向 | `OATH-6c` · [amcl_trajectory_and_error.png](../practice/results/oath-stage6c-amcl-20261128/amcl_trajectory_and_error.png) |

---

## 二、每周详细汇报内容与演示 Step

### 第 1 周：论文机制拆解 + 原论文 25 任务离线基准复现

- **汇报重点（讲清论文 + 体现代码审计功底）**：
  1. 用一张图讲清 OATH 三阶段：**Adaptive Halton 障碍感知采样 + Dijkstra 距离矩阵** -> **凝聚层次聚类 + CWA 能力加权竞标** -> **MILP 簇内最优选点排序 + 异步事件重聚类**。
  2. 对比作者公开代码 [OATH_Planner](../../references/OATH_Planner)（`e92537d`）与本地复现实现 [core.py](../practice/oath/core.py) / [run.py](../practice/oath/run.py)：
     - **25 个取货点两两共 300 对 Dijkstra 距离**，按作者 CSV 三位小数精度逐项一致；
     - 四车 25 项取送基准两者均实现 **`25/25` 完成**：作者基准 `upstream`（`22 轮`、总里程 `385.35`、虚拟时间 `98.40`），本地完整载荷与开放终点模型 `paper`（`16 轮`、`325.20`、`110.90`——总里程降低 `15.6%`，并在该配置下解决了作者代码 25 批均退化为单任务的问题）。
- **本周演示 Step（离线终端 + 现成高清图）**：
  1. 直接向老师展示离线采样与分簇图：[halton.png](../practice/results/oath-stage1-20261129-135414/official-paper/halton.png)、[clusters.png](../practice/results/oath-stage1-20261129-135414/official-paper/clusters.png)。
  2. 现场快速重跑验证脚本（约 10 秒出全套审计结果）：
     ```bash
     cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
     "$(realpath ../references/oath-env)/bin/python" practice/oath/verify.py practice/results/oath-stage1-20261129-135414 "$(realpath ../references/OATH_Planner)"
     ```
- **给第 2 周留悬念**：“目前路网和分配器是在正方形假设墙体和虚拟汽车上跑通的；下周我要把这套建图和路网搬到我们真实的 Gazebo 变电站里，看看变电站里的采样和真实导航距离对不对。”

---

### 第 2 周：变电站真地图建模 + Adaptive Halton 加密验证 + 场景设计思考

- **汇报重点（体现实验洞察：不只是调包，而是发现了测试地图问题）**：
  1. 展示如何从 ROS `OccupancyGrid`（[occupancy.npz](../practice/results/oath-station-roadmap-20261128/occupancy.npz)，覆盖纵深 `y ∈ [+16, -60] m`）扣除 `0.40 m` 车体半径与半格对角线净距后生成 **`2412` 顶点 / `6347` 无碰撞边** 的变电站 Halton 路网（`0` 条穿墙边）。
  2. **核心核查数据**：实际统计采样密度，贴近设备墙壁的 `0.47–0.65 m` 狭窄边缘带密度达 **`2.104 点/m²`**，开阔区域仅 **`0.487 点/m²`**，真实达到 **`4.32 倍`自适应加密**。
  3. **体现你的批判性科研思考（对比两个选点方案）**：
     - 指出最初用于快速回归的北广场 8 点集（[station-eight.csv](../practice/oath/fixtures/station-eight.csv)）虽然跑得快，但 `0/28` 点对被障碍物阻挡，无法凸显 OATH 的避障优势；
     - 于是将任务区南移至**变压器与开关柜密集区**——全站 12 点（[targets.csv](../practice/results/oath-station-roadmap-20261128/targets.csv)）有 **`77.3%`（51/66 对）** 直线被挡，而新设计的 **10 点障碍设备区展示集（`OATH-7a`）**在中等尺幅内实现 **`71.1%`（32/45 对）** 直线被真实设备阻隔、且首轮 4 簇零单点簇，既好看又能在 3 分钟内对比完。
- **本周演示 Step（离线对比 + 变电站 Case 1–6 动态边界测试）**：
  ```bash
  cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
  # 演示变电站真栅格 6 大动态用例（加任务/动态障碍/优先级/异步重聚类/故障回流）
  "$(realpath ../references/oath-env)/bin/python" practice/oath_review/test_oath_dynamic.py
  # 演示 12 点变电站三模式离线对比
  "$(realpath ../references/oath-env)/bin/python" practice/oath_review/benchmark_station.py
  ```
- **给第 3 周留悬念**：“离线数学验证和路网避障对比已经清晰了，下周我要打通宿主机算法与 `rb-fleet` 容器里 ROS 2 Nav2 的实时连接，在 3D Gazebo 里看两台车真正开起来、拍照片和点云，再配上分层 RViz 界面。”

---

### 第 3 周：ROS 2 / Gazebo 双车实机闭环 + 分层 RViz 指挥大屏现场演示

- **汇报重点（展示系统集成与工程可视化能力）**：
  1. 讲清双车系统架构（[ARCHITECTURE.md](ARCHITECTURE.md)）：宿主 HiGHS 求解器 via Unix Socket -> 容器内 `oath_station` -> `/fleet/oath/execution` -> `dispatcher` 独占租约 -> Nav2 + 实车传感器采样回调。两台同型 RB-Watcher 通过参数与传感器配置体现异构性：`robot`（`0.5 m/s`，拍照 `.png`）、`robot_2`（`0.25 m/s`，拍照 `.png` + 激光点云 `.pcd`）。
  2. 展示 **7 个独立 `/oath/viz/*` RViz 图层**（路网、动态障碍、彩色分簇胶囊包络 + 首轮初始分簇对比外框、任务柱/方块及高优光环、双车位置/能力、竞标分与派单箭头、右上角实时 HUD 看板）。
  3. 强调**防作弊 / 可追溯机制**：每一个成功点都有唯一的执行令牌（`token`），必须在收到 Nav2 终态后捕获时间戳新鲜的真 `.png` / `.pcd` 文件，且支持轨迹积分交叉核验误差 **`0.0 m`**。
- **本周演示 Step（老师面前现场操作 3D Gazebo + RViz，现已升级为一键 `bash 演示.sh obstacle oath`）**：
  - **终端一键启动（已自动完成底图调暗、RViz 对准变压器走廊、1.5 秒首轮缓存等待并出车）**：
    ```bash
    cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
    bash 演示.sh obstacle oath
    ```
  - **若需先对照无聚类基线“为什么看不到分簇”，再切回 `oath` 现场展示升级前后反差**：
    ```bash
    bash 演示.sh obstacle dijkstra_nearest   # 无分簇基线
    bash 演示.sh obstacle oath               # 彩色胶囊/凸包分簇 + 首轮 [R1] 参照 + Halton 绕障线
    ```
  - **讲解重点**：把 RViz 和 Gazebo 视角对准 `y = -18 m` 变压器走廊，指着屏幕上：1）Halton 青蓝细线绕着变压器实体建网；2）Round 1 四个彩色封闭包络 `C0(P05,P06,P09,P10)`、`C1(P07,P08)`、`C2(P01,P02)`、`C3(P03,P04)` 与圆环套圈把同侧通道任务聚在一起；3）跑完打开最新 `practice/results/session-fleet-*/oath-evidence/` 下的 `.png`/`.pcd` 实采证据。
  - **演示完关闭**：终端 `Ctrl+C`（或运行 `bash robotnik.sh stop fleet`）。
- **给第 4 周留悬念**：“静态情况下两台车已经能稳稳协同收工。接下来我要加入论文最核心的卖点——**中途突然封路设障、临时插急单、1 号车中途掉线**，拿 OATH 和两种传统贪心算法跑同一张动态时间表。”

---

### 第 4 周：动态突发事件实机受控对照 —— 全面展现 OATH 优越性

- **汇报重点（用数据说话，集中打磨核心论文卖点）**：
  1. **实验设计的严谨性（导师最看重控制变量）**：使用同一仿真时钟事件控制器（[run_gazebo_dynamic.py](../practice/oath/run_gazebo_dynamic.py)），三种算法从完全相同的出生点冷启动，在相同相对仿真时刻（跨组请求偏差 **`0.0 s`**）收到 5 条外部事件：`15.4 s` 在核心通廊投放实体路障 -> `20.3 s` 新增特殊点 `D01` -> `22.4 s` 提为 `high` -> `35.0–43.4 s` `robot` 软下线再恢复。
  2. **对比实验硬核成果（静态 vs 动态 & 开阔 vs 跨障的双重视角）**：
     - 静态无障广场（8 点）下欧氏最近稍快（`98.0 s` vs OATH `106.4 s`）；
     - **一旦切入真实动态突发场景（9 任务，`OATH-6a`）**：**OATH 以 `96.6 s`、`46.48 m` 总里程、`49.23 s` 特殊完成等待**完胜 **欧氏最近（`116.2 s`、`52.79 m`，OATH 快 `16.9%`）** 和 **Dijkstra 最近（`133.0 s`、`60.80 m`，OATH 快 `27.4%`）**；
     - **切入跨变压器 10 点障碍动态场景（11 任务含西通道围栏 + `D01` + `offline/online`，`OATH-7a` `gazebo-dynamic-v4`）**：四模式全部 **`11/11` 零失败**且均触发 `costmap 0 -> 34/38/49/35`；其中 **`oath` 对紧急高优单 `D01` 响应最快**（分配等待 **`13.3 s`** / 完成等待 **`109.9 s`**，较 `euclid`/`oath_scarcity` 的 `22.4 s / 142.8 s` 和 `dijkstra` 的 `19.6 s / 136.5 s` 更敏捷），而因 `robot_2` 顺带跨接普通单 `P01` 使原版总完工 `302.4 s`，这也自然引出第 5 周的稀缺保护改进（`oath_scarcity` 压回 **`231.7 s`**、并把总完工提升 **`-23.4%`**）。
  3. **严谨表达边界**：注明“这是在特定突发事件序列下 $N=1$ 受控试次的实测对比，OATH 因聚类局部收口避免跨区反复折返、且收到旧令牌终态才重派（`0` 重复/错乱派单）”。
- **本周演示 Step（课堂/组会“现场突发事件”互动演示）**：
  - 用 `bash 演示.sh obstacle oath` 拉起变电站 10 点障碍区 + RViz 大屏后，在 **新终端** 逐条注入与 `obstacle-showcase-events.json` 同源的突发事件（推荐间隔 10 秒敲一次）：
    ```bash
    # ① 当场在西侧通道 [-5.0, -15.5] 刷出物理检修围栏（Gazebo 出现实体障碍 + Nav2 代价层变红 + Halton 路网删边重算！）
    bash robotnik.sh oathctl inject_obstacle '{"xy":[-5.0,-15.5],"size":[0.6,0.6]}'
    # ② 当场临时插入高优先级点云任务 D01
    bash robotnik.sh oathctl add_task '{"id":"D01","type":"special","xy":[-5.0,-25.5],"priority":"high"}'
    # ③ 模拟 1 号车突然故障软下线，观察旧令牌先取消释放后停摆，再恢复上线重新领单
    bash robotnik.sh oathctl offline '{"robot":"robot"}'
    sleep 8
    bash robotnik.sh oathctl online '{"robot":"robot"}'
    ```
  - 现场切出对比柱状图：[gazebo_dynamic_comparison.png](../practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_comparison.png) 与障碍区四模式对照图：[gazebo_obstacle_comparison.png](../practice/results/oath-stage7-obstacle-showcase/gazebo_obstacle_comparison.png)。
- **给第 5 周留悬念**：“老师，虽然动态场景 OATH 赢了很多，但我们在对照第 2～4 周所有日志时发现一个共性现象——2 号特种车因为啥都会但跑得慢（`0.25 m/s`），原版算法里它经常顺手抢走普通拍照任务，结果把 1 号快车晾在旁边空闲等待 `27～128 秒`！下周我针对这个问题做一个改进算法消融。”

---

### 第 5 周：针对瓶颈 `R9` 的算法创新与消融实验（`oath_scarcity`）

- **汇报重点（展现你从复现到独立创新的研究能力）**：
  1. **问题提出与数学设计**（[inspection.py](../practice/oath/inspection.py)）：
     - 保留原版 `mode='oath'` 一字不改作为论文忠实对照组；
     - 新增 `mode='oath_scarcity'`，叠加两项机制：**按任务类型分离聚类**（消除普通与特殊任务混在同一簇内） + **动态稀缺能力惩罚（`SCARCITY_BID_FACTOR = 4.0`）**（只要仍有独占 `kind=2` 任务积压且普通单存在另一台在线可达车，就惩罚慢速通才跨界抢普通簇；一旦稀缺单清零或快车掉线不可达，惩罚自动瞬时降回 `1.0` 保底协同）。
  2. **实测收益与客观权衡剖析（最加分！）**：
     - **离线 12 点长廊**：虚拟完工 **`324.38 -> 289.44 s`（`-10.8%`）**，1 号快车空闲 **`128.04 -> 64.16 s`（`-49.9%`）**，通才错接普通单由 `2` 降至 **`0`**；
     - **10 点障碍设备区（`OATH-7a` 离线 + Gazebo 实跑双验证）**：离线 `195.07 s`（vs `oath 227.52 s`、`euclid 220.90 s`、`dijkstra 206.22 s`）领先全部基线；**Gazebo 静态真值实跑（`gazebo-static-v3`）**同样以 **`214.9 s`** 夺得四模式最快（较 `euclid 231.7 s` 快 `7.3%`、较 `dijkstra 240.1 s` 快 `10.5%`、较原版 `oath 285.6 s` 快 `24.8%`），消除通才错接普通单（`2 -> 0`），特检平均等待由 `103.13 s` / `135.57 s` 降至 **`64.87 s`（`-37.1%` / `-52.2%`）**，快车空闲压至 **`56.7 s`**；动态 11 任务（`gazebo-dynamic-v4`）较原版 `oath` 将总完工由 `302.4 s` 降至 **`231.7 s`（`-23.4%`）**、快车空闲由 `157.5 s` 降至 **`59.5 s`**；
     - **Gazebo 8 点实跑**：特殊任务平均派单等待静态 **`28.70 -> 6.30 s`（`-78.0%`）**、动态 **`28.47 -> 16.10 s`（`-43.4%`）**，动态下快车空闲压缩到 **`0.7 s`**；
     - **体现严谨性的反面洞察**：1）静态 8 点收尾仅剩 `P04` 时惩罚归零，引发慢车截胡多 `10.5 s`（`R13` 尾单锁定）；2）11 任务动态中 `dijkstra_nearest` 因断电瞬间恰在西通道就近收尾录得 `225.4 s / 119.91 m` 小幅胜出，而 `oath` 在紧急单 `D01` 响应上最快（`13.3 s`）；由此引出“拆分单因子消融 + 尾单 ETA 协同让渡”的深化思路。
- **本周演示 Step（图 + 真机模式切换展示）**：
  - 展示消融权衡图：[scarcity_gazebo_tradeoffs.png](../practice/results/oath-stage6b-20261128/scarcity_gazebo_tradeoffs.png) 与障碍设备区 4 模式对照图：[gazebo_obstacle_comparison.png](../practice/results/oath-stage7-obstacle-showcase/gazebo_obstacle_comparison.png)。
  - 实机上只需运行 `bash 演示.sh obstacle oath_scarcity` 切换消融模式（或用 [verify_scarcity_6b.py](../practice/oath_review/verify_scarcity_6b.py) 与 [verify_obstacle_7.py](../practice/oath_review/verify_obstacle_7.py) 一键打印全部对照与审计回执）。
- **给第 6 周留悬念**：“前面 Gazebo 对照为了剥离定位漂移影响、纯粹评价调度算法优劣，我们启用了仿真地图真值矫正（`truth_map_tf:=true`）。工程落地前最后一步，我必须把定位切回**真实的激光 AMCL**，压力测试算法在定位有漂移甚至失败时的表现。”

---

### 第 6 周：真实 AMCL 定位压测、越界恢复与系统边界收官总结

- **汇报重点（工程可信度拉满：实事求是汇报极限与边界）**：
  1. **真实 AMCL（`truth_map_tf:=false long_routes:=true`）实测**：
     - 在已校准 8 点场景，真实 AMCL 也能完成 **`8/8` 采样存证**（`132.3 s`），但通过独立 Gazebo 真值探针 [amcl_pose_probe.py](../practice/oath/amcl_pose_probe.py) 回查实车停靠坐标发现：`robot_2` P95 定位误差 `1.48 m`，`P03` 和 `P08` 实停偏差分别达 `1.27 m` 与 `1.12 m`（按 `0.55 m` 严格停靠阈值回查仅 `6/8` 达标，且 11 月 29 日另一次演示曾录得 `7/8`、`P04` 失败）；
     - 在 54 米 12 点长廊 400 秒时限下，双车长期运行 TF 定位相对真值误差 P95 放大至 **`3.93 m / 4.65 m`**，时限内完成 **`8/12`**（`P06` 三次因 `"Goal was in lethal cost"` 终态失败），且在真实运行中触发了一次 **`P11` 失败 -> 跨车自动接手（`peer_reassignments = 1`）**。
  2. **工程鲁棒性增强**：引入 **`0.8 m` 有界离图起点恢复**（[core.py](../practice/oath/core.py) `recovery_start()`）：仅当车体落入安全净距边界外侧、但仍完全位于已知自由栅格内时，才在 `0.8 m` 半径内吸附至最近连通顶点并计入接近路程；超半径、未知/占据单元或跨动态障碍严格拒绝。
  3. **明晰研究边界与下一阶段展望**：
     - 公开报告 `LTL-D*` 已完成 Jazzy 编译与 4 顶点最小删边验证，但变电站实际航线由 Nav2 `SmacPlanner2D` + 局部代价层执行；在线 LLM 前端尚未接入真实模型 API，已通过 `/oath/command` 留好结构化入口；
     - 提出后续最值得开展的三步深化方向：**单车定向拍照联动双车高优点云复核工单**、**类型分簇与稀缺惩罚单因子拆解重复实验（$N \ge 5$）**、以及**尾单 ETA 让渡规则**。
- **本周演示 Step（展示误差分析图 + 一键全量回归验收）**：
  - 展示图：[amcl_trajectory_and_error.png](../practice/results/oath-stage6c-amcl-20261128/amcl_trajectory_and_error.png)。
  - 一键运行全项目 7 套独立复核回归脚本展示零报错结项证据（含宿主与容器 `--ros`、`OATH-6a/6b/6c` 与 `OATH-7`）：
    ```bash
    cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
    v="$(realpath ../references/oath-env)/bin/python"
    "$v" practice/oath_review/test_rviz_viz.py
    podman run --rm --entrypoint bash -v "$PWD/practice:/practice" localhost/liang-rbwatcher:jazzy-cyclone -lc "source /opt/ros/jazzy/setup.bash && python3 /practice/oath_review/test_rviz_viz.py --ros"
    "$v" practice/oath/test_inspection.py practice/results/oath-station-roadmap-20261128 "$(realpath ../references/OATH_Planner)"
    "$v" practice/oath_review/test_oath_dynamic.py
    "$v" practice/oath_review/verify_dynamic_6a.py
    "$v" practice/oath_review/verify_scarcity_6b.py
    "$v" practice/oath_review/verify_amcl_6c.py
    "$v" practice/oath_review/verify_obstacle_7.py --static-subdir gazebo-static-v3 --dynamic-subdir gazebo-dynamic-v4
    ```

---

## 三、现成极简演示命令备忘卡（随时拷贝即用）

1. **课堂一键演示（支持 `[eight|obstacle]` 与 `[euclid_nearest|dijkstra_nearest|oath|oath_scarcity]`）：**
   ```bash
   cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
   bash 演示.sh                         # 原 8 点广场（默认 mode=oath）
   bash 演示.sh obstacle oath           # 推荐汇报：跨变压器 10 点障碍区 + 彩色胶囊分簇 + [R1] 首轮外框
   bash 演示.sh obstacle dijkstra_nearest  # 对照无分簇基线
   bash 演示.sh obstacle oath_scarcity  # 对照稀缺感知优化模式（10 点静态 214.9 s 最快）
   ```
   > 提示：请在 Ubuntu 本机未锁屏桌面环境直接运行，RViz 会自动居中 `x=1, y=-18` 设备区并等待 `1.5 s` 确保首轮外框加载完成后再出发；退出时按 `Ctrl+C` 或运行 `bash robotnik.sh stop fleet`。
2. **批量无头对照命令（`--headless` 绕开 Wayland 前台 `gz sim -g` 限制，跑完用 `verify_obstacle_7.py` 一键出图）：**
   ```bash
   cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
   v="$(realpath ../references/oath-env)/bin/python"
   "$v" -u practice/oath/run_gazebo_dynamic.py --headless --static \
     --sites practice/oath/fixtures/station-obstacle-showcase.csv \
     --map practice/results/oath-station-roadmap-20261128/occupancy.npz \
     --timeout 600 --mode euclid_nearest --mode dijkstra_nearest --mode oath --mode oath_scarcity \
     --out practice/results/oath-stage7-obstacle-showcase/gazebo-static-v3
   ```
