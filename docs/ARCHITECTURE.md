# OATH 架构与开发边界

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

`station_roadmap.py/StationRoadmap` 读取与 ROS OccupancyGrid 同向的行列浮点分辨率和原点位姿。它将未知及占据区域纳入净距，以保守的栅格净距阈值选连通自由区，在自由区用作者 Halton 序列与接受概率采样，再对 Delaunay 每条边做整条几何覆盖检查。继承 `Roadmap.distance()` 使用图上 Dijkstra。静态图按共同机器人净距构造，接到动态系统后需要基于地图版本更新或重建该图。
