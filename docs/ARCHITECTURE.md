# OATH 架构与开发边界

> 本页记录 OATH 的建模与历史开发边界。当前实验分层、任务程序与分配器、PX4 和批量对照见 [平台架构](PLATFORM_ARCHITECTURE.md)。原文中 `practice/results/` 下的日志仅保存在当时的工作区。可直接查看的实验材料见[公开归档索引](results/)。

第一阶段在 `practice/oath/` 运行，与现有 ROS 2 包分开。固定版本 OATH 位于同级 `../references/OATH_Planner/`；中间矩阵、每轮分配和求解记录输出到 `practice/results/`。第二阶段在独立 ROS 2 包中通过现有执行层接收真实动作结果。

## 现有 ROS 2 平台

| 项目 | 实际识别值 |
|---|---|
| 宿主与运行环境 | Ubuntu 26.04.1 LTS。Podman 容器运行 ROS 2 Jazzy、Gazebo Harmonic 8.15.0、Nav2 1.3.14 和 Python 3.12。独立算法用宿主 Python 3.14 虚拟环境。 |
| 世界、模型和命名空间 | 官方包 `electrical_substation_world/worlds/electrical_substation.world`。用 `spawn_robot.launch.py` 在同一世界生成两台 `rbwatcher`，命名空间 `/robot`、`/robot_2`。 |
| 地图和定位 | 双车读取工作坊 `demo_map.yaml` 保存的 5 cm 栅格，使用 `map_server` 和 AMCL。实际地图 789×1549，`/robot/map` 的帧为 `robot_map`，原点 (-29.371, -60.367)。话题 `/{robot}/map`、`/{robot}/amcl_pose`、`/tf`。 |
| Nav2 和实际执行 | 两车 `NavfnPlanner` 全局规划、`RotationShimController` 包装 DWB 局部控制。Action 为 `/{robot}/compute_path_to_pose` 和 `/{robot}/navigate_to_pose`。 |
| 双车操作 | `platform.launch.py`、`navigation.launch.py` 启动 `/fleet_dispatcher`。`/fleet/assign` 和 `/fleet/cancel` 使用 `ManageTask`，`/fleet/patrol`、`/fleet/status`、`/fleet/inspection` 使用 Trigger，`/fleet/review` 使用 SetBool。调度器直接调用双车 NavigateToPose，采样完成后更新工单。 |
| 单车行为树 | 官方 `/execute_behavior_tree` 接受任务 XML，`equipment-inspection.xml` 在 Nav2 到位后触发 `/equipment_patrol/capture`。双车当前可复用的执行层是 `station_fleet/scripts/dispatcher`。 |

Robotnik 源码版本为 `9ef92fb7e652293c9c66a713c4d937700023ea96`，两处已有补丁位于原嵌套仓库及项目备份。工作区源码在 `practice/fleet_ws/src/station_fleet/`，生成的 install 和 build 位于同级。 [原始工作坊](https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop)

## 论文、作者源码与调用对应

所有作者文件名均以 `lmco/ltl_automaton_planner/` 为基准。代码在该目录内的 `ltl_automaton_planner/`，配置在 `config/`。参考仓库固定为 `e92537df9adab63200cdb9e55116c73e2df90c23`。仓库根目录无统一许可证文件，`ltl_automaton_planner` 和 `ltl_automaton_msgs` 的包声明 MIT，`interfaces_hmm_sim` 有 MIT 文件，`ros_ltl2ba-ros2` 附 GPLv2 文本。作者 README 指定 Humble 和 Ubuntu 22.04。当前用隔离 Python 环境调用可独立执行的算法部分。 [作者源码](https://github.com/NancyLi02/OATH_Planner/tree/e92537df9adab63200cdb9e55116c73e2df90c23)

| 模块 | 实际算法、接口和差异 |
|---|---|
| IV-A / (4) | `Adaptive_Halton.py/rejection_sampling` 在 20×20 地图用基数 2、3，种子 42，参数 0.3、0.4、0.5、0.2，生成 1000 个采样点。参考墙线来自 `wall.yaml`。本地 `core.py/Roadmap` 加入取、送、机器人起点，Delaunay 无向边逐条与 0.1 的方端缓冲墙体判交。作者 Halton 可视化只画方向索引满足条件的边，Dijkstra 预处理使用完整的无向无碰撞边。 |
| IV-A / (5) | `multi_source_dijkstra.py/dijkstra_sparse_with_prev` 接收邻接图和源顶点，返回距离及前驱。作者脚本只导出取货点间的无向对。这里复用函数，并把取货、送货和起点纳入完整矩阵。默认 25 任务的 300 个取货对经三位小数舍入与仓库文件逐对相等。 |
| IV-B / Algorithm 1 | `CostMapClusterer.cluster` 接收未分配任务的距离子矩阵，使用 average linkage 的预计算距离凝聚式聚类。作者固定 `K=4` 并裁剪到剩余任务数，簇中心为取货坐标均值。独立程序将实算矩阵传入作者类的同一方法。作者类对缺值可回退曼哈顿，独立用例验证所有取货点连通。 |
| IV-B / (6)–(9) | `TaskAssignNode._compute_psi_for_cluster` 用 `(N+0.001)/sum(N+0.001)`，`_normalize_capability` 用 `U/sum(abs(U))`，`_gamma_rk` 做内积。竞标代码用 `(distance+0.000001)/gamma`，先强制检查簇中至少一种能力值为 1。作者给完全不兼容的竞标记 0。源码 `_robot_cluster_score` 的距离为欧氏，`paper` 模式沿碰撞检查后的 Halton 图到簇中心。若中心落在墙内，论文模式取最近可连通路网点作代理，两种中心坐标均写入 CSV。 |
| IV-B / Algorithm 2 | `taskassign_cluster_node.py/CWA.initial_cluster_assignment` 逐车选择最低有效分。后到的更低分取代当前中标者，原中标者继续投标。相同得分保留先到者。独立代码原样调用作者 CWA 类，纯定义通过 AST 从固定提交加载，避免 ROS 导入或生成脚本的顶层副作用。 |
| IV-B / (10) | `generate_task_sequences` 先过滤能力不匹配的取货和缺少送货配对的任务，才调用 `MILP.py/ClusterTaskPlanner.plan_cluster_tasks`。作者模型选取变量 `y`、送货激活 `z`、弧 `x` 和顺序 MTZ，写的是 `1 <= sum(y) <= robot_capacity`，没有沿弧的载荷变化。共享送货点只访问一次。起始边和缺失表项用欧氏距离，路径回到 start 的弧计入优化成本，返回序列省略回程。目标仅最短，实测通常每组只选一项。 |
| 论文模型适配 | `core.py/solve_mapd` 单独实现取送配对激活、入出度、MTZ、先取后送和沿弧装载变化。容量限制峰值，批大小 3 是独立的实验参数。采用先最大化选中数量、再最小化路网代价的词典序目标和开放终点，每项单独表示虚拟交付。论文 (10) 的逐点访问等式与可选子集同时需要激活变量，公式中也无显式的载荷递推，因此此处是有记录的建模补全。两种模型继续使用 Gurobi 14.0.0。 |
| 异步任务组 | 作者 `benchmark_cluster_node.publish_task_request` → `planner_cluster_node.assign_new_task` → `/{robot}/cluster_request` → `TaskAssignNode.assign_new_cluster`。初始阶段用多车 CWA，后续请求按单车择最低有效簇。选中任务通过 `assigned_points_global` 移出待分配池并更新聚类。独立 `run.py/simulate` 用完成事件优先队列更新位置和任务状态，活动车辆继续原批次，空闲车辆可以竞标。 |
| IV-C / 动态障碍 | `Gen_LTL.py/generate_ltl_formula` 和 `planner_cluster_node.generate_ltl_formula` 从路线生成顺序公式，`build_and_run_automaton` 构建 Büchi 与转移系统乘积并规划。障碍消息进入 `planner_cluster_node.obstacle_update_callback` 队列，下组更新图。如果当前路线被挡，`benchmark_cluster_node.check_path_for_new_obstacle` 请求重规划。分配节点自身没有对应的障碍代价重建订阅。作者 README 还指向校内 Git LTL-D* 依赖，阶段三需验证可构建性。 |
| Section V / 新增任务与优先级 | `llm_command_parser_node.py` 解析新增任务、障碍更新、修改优先级并发布结构消息。`TaskAssignNode.add_task` 更新点位、能力维度及配对，重建聚类并向空闲机器人发出单任务竞标。作者预计算矩阵缺失项可能回退曼哈顿。优先级走独立回调和高优先级队列。 `showmove_node.py` 读机器人位姿、有效任务、失败、障碍、优先级和计时等消息并绘图。 `benchmark_cluster_node.py` 推进运动、执行路径并上报事件。 |

[论文 IV-A 至 V](https://arxiv.org/html/2510.14063v2#S4)

## 第二阶段接口现状

`practice/oath/probe_station.py` 从 `/robot/map_server/map` 获取 OccupancyGrid，按原点、分辨率和方向恢复世界坐标，未知区域按障碍计算净距。程序从站内两米间距候选点中取分散点，两台车的 ComputePathToPose 返回成功且路径末端距目标 0.15 米内才入选。目前得到 12 点的实际规划证据。

后续 `oath_fleet_planner` 需要给现有执行层增加可接收任意任务坐标的适配接口。现有 `/fleet/assign` 只接受预登记任务 ID 和可选的指定车辆，响应表示接单。批次闭环需要独立接收动作和采样结果。机器人尺寸、未知区域、安全余量及动态障碍都要进入接入后的实际栅格路网。探测阶段的 Nav2 规划长度用于确认候选点可达。

---

## 变电站 Stage-2 系统集成方案与架构设计 `[待验证 / 设计冻结]`

### 1. OATH 模型向变电站双 RB-Watcher 平台的映射适配

| OATH 原论文概念 | 变电站双车平台实际对应 | 适配规则与设计约束 |
|---|---|---|
| 连续二维环境与 `wall.yaml` | `/robot/map_server/map` 5 cm 栅格地图（789×1549，原点 `(-29.371, -60.367)`，`robot_map`） | 从静态栅格提取膨胀障碍区（安全余量 $\delta_{\min} \ge 0.75\text{ m}$ 匹配 `probe_station.py`）；覆盖全站坐标域 `[-29.37, +10.08] × [-60.37, +17.08]`（实际活动通道区间参照 `probe_station.py` 与 `equipment-route.yaml`）。 |
| 异构机器人团队 $\mathcal{R}$ | 一号车 `robot`（0.50 m/s，`[visit, rgb]`）与二号车 `robot_2`（0.25 m/s，`[visit, lidar]`） | 能力向量按任务技能扩展：`普通巡查 (visit)` -> `[1, 1]`；`特殊相机/激光复核` -> 分别绑定 `[1, 0]` 或 `[0, 1]`（或设 3 类 `[visit, rgb, lidar]`）。 |
| 行程代价 $t(\pi_r^j, \pi_r^{j+1})$ | **时间感知代价** $\text{travel\_time}(u, v, r) = \frac{\delta(u, v)}{v_r}$ | 变电站双车存在 2:1 速度差（0.50 vs 0.25 m/s）。`CWA` 竞标距离 $\delta_{r,k}$ 与 `MILP` 目标必须按各车速度归一化为行程时间，否则慢速二号车会与一号车按相同距离权重抢单。 |
| MAPD 取送点对 $(o_i, d_i)$ | 变电站巡检点任务（原地拍照/扫描，或“巡检取样 -> 返回指定交接区/复核点”） | 对**纯巡检点位任务**，将交接点设为该点自身（零代价）或将 `solve_mapd` 参数化为支持无 `delivery` 节点的纯巡检 TSP 子集选择（`delivery=None` 时仅执行单点访问与采样），避免生成虚假回程。 |
| 簇数 $K$ 与批大小 $Q_r$ | $K = \max(3, \min(|\mathcal{P}_u|, K_{\text{cfg}}))$，保证 $K > |\mathcal{R}|=2$ | 当剩余任务 $\ge 3$ 时保持 $K \ge 3 > R$；在巡检模式下区分“单次批上限 `batch_size`”与“同时在途载荷容量 `capacity`”，默认按可配置 `batch_size` 控制单轮锁定任务数，避免慢车一次锁过多点位丧失异步重分配机会。 |
| 容器内 MILP 求解器 | 宿主机 `oath-env` 含 `gurobipy 14.0.0`；ROS 容器 `rb-fleet` 当前仅含 `numpy/scipy` | **Stage-2 求解后端解耦**：抽象 `solve_mapd_backend()` 接口，优先支持在宿主机 `oath-env` 作为独立规划微服务/进程运行 `gurobipy`，并同步提供基于容器内置 `scipy.optimize.milp`（HiGHS）的纯开源等价后端，保证 `rb-fleet` 容器无需升级或修改系统依赖即可离线/在线稳定运行。 |
| LTL-D\* 底层执行 | Nav2 `/{robot}/compute_path_to_pose` + `/{robot}/navigate_to_pose` | 保留 Nav2 真实局部避障与全局规划；当动态注入虚拟障碍或 Nav2 返回 `ABORTED`/超时时，同步触发 OATH 路网删边、缓存失效清理与剩余任务重聚类改派。 |

### 2. Stage-2 协同包与文件归属边界

为避免与现有 `station_fleet` 稳定基线冲突，并保持单一统一平台启动入口：
1. **核心调度与规划集成（Codex 负责）**：`practice/oath/` 与后续新增独立 ROS 2 包 `practice/fleet_ws/src/oath_fleet_planner/`，复用 `robotnik.sh start fleet` 同款 Gazebo 世界、双车 Nav2 与 `station_fleet` 执行/采样能力（通过扩展通用坐标派发接口或动作客户端直接对接 `/{robot}/navigate_to_pose`）。
2. **独立验证与可视化模块（Antigravity 负责）**：放在 `practice/oath_review/` 或独立 Git 分支；在核心算法状态话题稳定后，以只读订阅者（Observer Node）形式接入同一 ROS Domain 44（`rb-fleet`），**不重建独立仿真世界、不新建一次性启动脚本**。

---

## Gazebo 与 RViz 任务分配可视化及统一交互方案 `[设计方案]`

参考 OATH 官方项目主页（`llm-oath.github.io`）与 `showmove_node.py` 的视觉编码规范，为现有的 `rb-fleet` Gazebo + RViz 平台设计无侵入式可视化与交互体系。

### 1. 可视化话题与 RViz Marker 分层规范

由独立节点 `oath_visualizer` 订阅调度器发布的状态快照消息并输出标准 RViz 消息，现有 [rbwatcher.rviz](../practice/rbwatcher.rviz) 只需按图层挂载对应 Display 即可（零侵入）：

| 可视化要素 | ROS 2 话题与消息类型 | RViz 视觉编码设计（参考 OATH 演示） |
|---|---|---|
| **自适应 Halton 采样点与路网** | `/oath/viz/roadmap` (`visualization_msgs/MarkerArray`) | `SPHERE_LIST`（浅蓝半透明点，障碍附近高密区域自然凸显）+ `LINE_LIST`（淡灰细线表示无碰撞 Delaunay 可通行边）；动态障碍触发后被裁剪的边实时变红闪烁或移除。 |
| **动态障碍物与禁行区** | `/oath/viz/obstacles` (`visualization_msgs/MarkerArray`) | `CUBE_LIST` / `LINE_STRIP`（半透明深灰为静态已知墙体；高亮洋红/红色为运行时注入的新障碍区域）。 |
| **不同颜色的任务簇与边界** | `/oath/viz/clusters` (`visualization_msgs/MarkerArray`) | 按 `cluster_id` 使用 `tab10` 调色板；每个簇绘制地面半透明圆/凸包边界 `CYLINDER` / `LINE_STRIP` 及簇质心/代理锚点 `TEXT_VIEW_FACING`（标注 `C{k} ψ=[...]`）。 |
| **普通任务与特殊任务（及状态）** | `/oath/viz/tasks` (`visualization_msgs/MarkerArray`) | **形状区分类型**：普通巡检 `SPHERE`/`CUBE`，特殊相机任务 `CYLINDER`，特殊激光任务 `ARROW`/多面体；**状态区分颜色/边框**：待分配（亮色）、高优先级（金色放大外圈 + 脉冲标记）、执行中（匹配归属车颜色）、已完成（灰色半透明）、失败/不可达（黑色叉号）。 |
| **机器人能力、状态与竞标得分** | `/oath/viz/robots` (`visualization_msgs/MarkerArray`) | 在每台车上方（`z=1.3 m`）跟随 `robot_map -> {robot}_base_link` 绘制 `TEXT_VIEW_FACING` 悬浮铭牌：显示 `robot_id | speed | skills U_r | 状态(idle/moving/sampling/offline)` 以及本轮对各簇的 `γ_rk` 与竞标 `score_rk` 摘要。 |
| **分配结果与任务访问顺序** | `/oath/viz/assignments` (`visualization_msgs/MarkerArray`) | 用匹配机器人主色（如 `robot` 青蓝、`robot_2` 橙红）的编号标签 `#1 -> #2 -> #3` 及有序虚线连接当前分配批次内的任务访问顺序。 |
| **机器人规划路径** | `/{robot}/oath_planned_path` + `/{robot}/plan` (`nav_msgs/Path`) | 同屏对比显示 OATH Halton 拓扑路线（细虚线）与 Nav2 实际平滑全局轨迹（粗实线），直观呈现路径一致性。 |
| **任务池与重聚类过程面板** | `/oath/viz/hud_summary` (`std_msgs/String` JSON) + RViz 屏幕标记 | 在地图固定角落显示实时汇总面板：`Round # | Pending / Assigned / Done / Failed | 触发原因(Initial / Async / AddTask / Obstacle / Priority)` 及最近一次重聚类前后对比。 |

> **Gazebo 同步提示**：当通过交互触发“新增虚拟障碍物”时，可同时调用 Gazebo `gz service -s /world/default/create` 生成对应尺寸红白警示围栏实体（或路障盒），实现 **Gazebo 物理世界 + Nav2 代价地图 + OATH Halton 路网 + RViz Marker** 四端同步。

### 2. 统一交互接口设计（无缝融入现有控制台）

不新增平行控制台进程，而是沿用 `bash robotnik.sh console` 模式扩展统一的服务接口集合：

| 交互能力 | 统一 ROS 2 服务 / 话题契约 | 触发途径 | 调度器内部联动动作 |
|---|---|---|---|
| **在线新增任务** | `/oath/add_task` (`AddTask.srv` 或扩展 `ManageTask`) | 控制台命令 / 测试脚本 / 可选 LLM 解析器 | 校验坐标与地图安全距 -> 插入 `Roadmap` 并做局部 Delaunay 连接 -> 清除受影响距离缓存 -> 仅对未分配任务重聚类并唤醒空闲车竞标。 |
| **修改任务优先级** | `/oath/set_priority` (`SetTaskPriority.srv`: `task_id, priority`) | 控制台命令 / 测试脚本 / 可选 LLM 解析器 | 更新 `high/normal/low`；高优任务入抢占队列并在下轮计算 $\text{score}_{r,k}$ 时按比例加权。 |
| **暂停 / 恢复任务调度** | `/oath/pause` (`std_srvs/SetBool`) | 控制台命令 | 暂停向机器人下发新批次（不中断已有底层安全停靠），恢复后立即按当前空闲车与剩余池重新触发聚类竞标。 |
| **注入障碍物事件** | `/oath/inject_obstacle` (`InjectObstacle.srv`: `polygon_xy, spawn_gz`) | 控制台命令 / 自动化实验脚本 | 剔除碰撞 Halton 边 -> 调用 `cache_clear()` -> 检测受影响正在执行路径是否被截断 -> 触发相关任务重入池与局部重规划。 |
| **注入任务/车辆异常** | `/fleet/{robot}/available` (`SetBool`, 已存在) + `/oath/fail_task` | 控制台 `4/5/6/7` / 自动化故障实验 | **明确标记为扩展功能**：软下线或模拟故障车辆 -> 取消当前 Nav2 Goal -> 未完成任务退回待分配池并立即触发可用车重聚类接管。 |


`station_roadmap.py/StationRoadmap` 读取与 ROS OccupancyGrid 同向的行列浮点分辨率和原点位姿。它将未知及占据区域纳入净距，以保守的栅格净距阈值选连通自由区，在自由区用作者 Halton 序列与接受概率采样，再对 Delaunay 每条边做整条几何覆盖检查。继承 `Roadmap.distance()` 使用图上 Dijkstra。静态图按共同机器人净距构造，接到动态系统后需要基于地图版本更新或重建该图。

## OATH-2b / OATH-3 实现接口

`practice/oath/inspection.py` 管理纯巡检任务、异步分配和故障回流。 `InspectionFleet.allocate()` 在有限距离的连通分量内先聚类，再用原作者 CWA 竞标。速度用于竞标和路线成本。 `inspection_route()` 用 SciPy HiGHS 做开放路线 MILP，优先选择高优先级任务再最小化行程时间。虚拟取送仍走 `core.py/solve_mapd()` 的 Gurobi 模型。连通图通过 `add_task_anchor()` 添加安全连线，`add_obstacle()` 更新可通行区域、裁边并清除距离和起点缓存。

`practice/oath/live.py` 运行在宿主的独立虚拟环境。容器内 `oath_fleet_planner/scripts/oath_station` 经共享目录的 Unix socket 发送位姿和终态，接收算法派单。ROS 2 `/fleet/oath/execution` 由原 `fleet_dispatcher` 提供，独占租约防止旧菜单与 OATH 同时发目标。仍由调度器执行原 Nav2 Action，等新鲜相机或激光消息保存 PNG/PCD，再确认成功。每次执行使用唯一令牌，取消需要终态反馈。

| 供审查及可视化使用的实际接口 | 内容 |
|---|---|
| `/oath/command` · `station_fleet/srv/OathCommand` | `operation` 与 `payload_json`。支持启动、暂停、恢复、增任务、改优先级、注入障碍、软下线、故障模拟、重置和释放租约。 |
| `/oath/status` · `std_msgs/msg/String` | 持久 JSON 快照。含各任务状态、两车位置/速度/队列/执行令牌、当前轮竞标分、簇成员、psi/gamma、批次与指标。 |
| `/oath/roadmap` · `std_msgs/msg/String` | 持久 JSON 快照。含地图帧、路网顶点、边表、障碍及版本号。 |
| `/{robot}/plan` · `nav_msgs/msg/Path` | Nav2 发布路径。注入障碍后，判断当前路线或目标落入受影响范围才触发取消。 |

真实轨迹采样使用与原调度器一致的 TF 位置。 `trajectory.csv` 保留位置与仿真时钟，`events.jsonl` 保留分配耗时和状态迁移。计划用时来自路网距离除以车速。现有 ROS 中间件和求解器依赖均在各自进程内。

原巡检菜单中的相机与激光技能按教学任务配置，OATH 实验能力定义为 A=[1,0]、B=[1,1]。普通任务使用 RGB，相机在两台模型上均可用。特殊任务使用 PCD，由二号车承担。实际重派计数按重新开始的执行令牌统计，区分取消重派、跨车接手和执行失败。已达到重试上限且没有再派发的任务仅计失败。

## OATH-6c 路网起点恢复和论文扩展接口

- `core.py/Roadmap.recovery_start()` 在普通起点接入失败时寻找 0.8 米内最近的可连接顶点。 `station_roadmap.py/StationRoadmap.recovery_visible()` 把恢复线段转回原始栅格坐标，要求整段位于已知空闲单元且与动态障碍无交集。 `Roadmap.robot_distance()` 将首段长度计入 Dijkstra 起点成本。 `InspectionFleet.allocate()` 只把这个成本传给 MILP 的车辆出发弧。任务点、任务间距离和 Halton 图边仍使用完整安全净距。实际车体轨迹由 Nav2 规划和检测，恢复顶点仅用于调度估价。
- `/oath/status` 的 `graph_start` 表示原位可正常接图，`graph_snapped` 表示当前位置可用局部恢复，`snap_distance_m` 是恢复首段的米数。真正通过恢复起点分配了任务会在 `events.jsonl` 写入 `graph_snap`，含轮次、原位姿和顶点坐标。
- 论文 IV-A、IV-B 的 Halton、Dijkstra、凝聚聚类、CWA、MILP 和异步任务池已有独立运行结果。巡检单点访问和真实传感器存证属于场景适配，失败重试、受限离图恢复和 `oath_scarcity` 属于平台扩展。
- 论文 IV-C 的公开源码包含 `ltl_tools/{buchi,ts,product,dstar,ltl_planner}.py` 和 `ros_ltl2ba`。 `planner_cluster_node.py/build_and_run_automaton()` 用任务公式构建 Büchi 自动机，将其与 Halton 转移系统组成乘积图并调用 D*。重规划通过 `dstar_rewire()` 修改执行索引之后的计划。README 所引校内仓库在本机匿名访问要求认证，公开副本仍可独立检查。接入本平台需要把路网边和任务完成条件映射为带标签的转移系统，把确认完成的巡检动作回传为执行索引，并对注入障碍后的删边做乘积图重规划验证。当前长路线用 `SmacPlanner2D`、局部代价地图和 Nav2 控制器执行，LTL-D* 尚未接入变电站。
- 在独立 Jazzy 容器内，公开源码的 `ltl2ba` 与 `ltl_automaton_msgs` 编译成功，并为两处有序巡检任务生成了 Büchi 自动机。作者 D* 在四顶点图上生成了顺序正确的初始计划。构造后缀状态时，作者实现会读取位置和载荷两个状态分量，验证用例为纯巡检保留了固定的 `unloaded` 状态。删去近路和提高近路代价的两项原版重规划均在 `DStar.top_key()` 对空队列取最小时抛出异常。在临时副本中仅加空队列退出条件，删边试验成功绕行并保留原任务顺序。该试验仅验证了一个最小场景，工程接入还须覆盖无路可走、运行中更新、多轮更新、真实路网规模和执行进度同步。 [编译结果](../practice/results/oath-stage6c-amcl-20261128/ltl/ros-build-and-buchi.log) · [原版删边日志](../practice/results/oath-stage6c-amcl-20261128/ltl/dstar-smoke.log) · [临时修正验证](../practice/results/oath-stage6c-amcl-20261128/ltl/dstar-queue-probe.log)
- 论文 Section V 的 `llm_command_parser_node.py` 订阅 `/human_instruction`，调用模型并发布加任务、障碍和优先级消息。现有 `oathctl` 已能向 `/oath/command` 提交对应的结构化请求 `add_task`、`inject_obstacle` 和 `set_priority`。后续可增加一个把自然语言译为这些字段的独立客户端，继续复用现有数据校验和任务租约。当前实验没有调用模型 API。

[OATH 论文 IV-C 与 V](https://arxiv.org/html/2510.14063v2#S4.SS3) · [作者公开仓库](https://github.com/NancyLi02/OATH_Planner)
