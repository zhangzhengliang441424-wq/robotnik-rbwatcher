# Robotnik RB-Watcher 变电站双机器人协同巡检 — 项目架构分析

> 维护者：Antigravity（项目架构师 / 科研分析师 / 代码审查工程师）  
> 最后更新：2026-11-28  
> 原始项目根目录：`/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher`

---

## 1. 项目概况与研究目标

本项目基于官方 ROSCon 2025 RB-Watcher Workshop（ROS 2 Jazzy + Gazebo Harmonic + Nav2 + BehaviorTree.CPP）构建变电站场景，旨在完成以下五个科研与工程目标：

1. **目标 1 · 变电站 Gazebo 仿真基线**：基于现有 Robotnik 官方项目稳定运行变电站 Gazebo 仿真场景。
2. **目标 2 · 双机器人自主巡检**：实现双 RB-Watcher 机器人在变电站内并行、自主覆盖巡检任务。
3. **目标 3 · 异构机器人动态任务分配**：在具备差异化速度与传感器/任务能力的双车之间实现动态任务分配算法。
4. **目标 4 · 异常事件触发任务重分配**：在机器人掉线、导航异常或采样异常时自动触发任务重分配与恢复。
5. **目标 5 · 多机器人协同决策**：实现感知联动复核、多车任务协同与防冲突/防死锁决策。

项目已有中文记录入口：
- [项目知识库.md](../项目知识库.md)（阶段交接记录与日常运行命令）
- [practice/README.md](../practice/README.md)（双车实验说明、案例八说明与操作台手册）
- [practice/Step2.md](../practice/Step2.md)（双车手动分步调试指南）

---

## 2. 目录结构与代码边界

为确保不破坏官方基线并与 Codex 协同开发，项目代码严格划分为三层边界：

```text
robotnik-rbwatcher/
├── robotnik.sh                  # [宿主机管理层] 容器构建、X11/GPU 穿透、task8/fleet/verify/console 启动入口
├── experiment.py                # [宿主机实验脚本] 早期 phase1/phase2 自动化实验与模型/overlay 工具
├── 项目知识库.md                 # [科研记录] 阶段交接与运行基线记录
├── .build-context/              # [容器构建上下文] Containerfile 与构建时 robotnik.sh 副本
├── .dockerignore                # Docker/Podman 构建忽略规则
├── .run/                        # [运行时临时目录] X11 xauth cookie 与本地缓存模型 workshop-actor.dae
├── logs/                        # [宿主机日志] build.log, simulation.log, phase1-*.log, upstream-commit.txt
├── docs/                        # [协作与架构知识库] PROJECT_ANALYSIS.md, AI_HANDOFF.md, AI_TASKS.md
├── src/
│   └── workshop/                # [官方只读基线层] Robotnik 官方 roscon2025_rbwatcher_workshop (jazzy-devel)
│       ├── README.md / README.es.md
│       └── src/                 # 11 个上游子模块（见 logs/upstream-commit.txt）
└── practice/                    # [自建研究层 — 核心开发工作区]
    ├── README.md / Step2.md
    ├── rbwatcher.rviz
    ├── task8-goal.yaml          # 官方 Task 8 四点巡逻 Action Goal
    ├── verify.py                # 自动化验收与对比实验脚本 (task8/fleet/dynamic/static/workshop)
    ├── fleet_ws/                # 自建 ROS 2 工作空间 (colcon build --packages-select station_fleet)
    │   └── src/station_fleet/
    │       ├── CMakeLists.txt
    │       ├── package.xml
    │       ├── srv/ManageTask.srv
    │       ├── config/
    │       │   ├── station.yaml               # 双车配置(速度/技能/出生点)、任务点、固定巡检路线
    │       │   ├── equipment-route.yaml       # 单车案例8全站8点拍照路线
    │       │   ├── equipment-inspection.xml   # 单车案例8单点行为树 (NavigateToPose -> TriggerService)
    │       │   ├── task8_detector.yaml        # HOG 工人颜色筛选参数
    │       │   ├── task8-site.png             # 案例8 5cm 栅格地图
    │       │   └── task8-substation.png
    │       ├── launch/
    │       │   ├── platform.launch.py         # 统一启动变电站世界、单/双车、RViz 与 dispatcher
    │       │   └── navigation.launch.py       # 单车私有 AMENT overlay + 激光/定位/Nav2（含3次重试）
    │       └── scripts/
    │           ├── dispatcher                 # 双车中心调度节点 (/fleet/* 服务、状态机、日志追踪)
    │           ├── allocation.py              # 选车策略接口 choose_robot(task, candidates)
    │           ├── evidence.py                # 采集保存 PNG (BGR8) 与二进制 XYZ PCD 点云
    │           ├── console                    # 值班员交互控制台节点
    │           ├── equipment_patrol           # 单车案例8路线调度与云台对准拍照服务
    │           ├── photo_overview.py          # 单车案例8双列 JPEG 总览图生成器
    │           ├── sim_odometry               # 案例8 Gazebo 真值位姿与速度控制桥接节点
    │           └── task8_worker               # 案例8动态行人出场触发节点
    └── results/                 # 历史仿真会话日志 (session-*)、巡检产物与验证结果 (verify-*)
```

### 2.1 官方层现状与修改红线

- 上游仓库 `src/workshop` 记录在 `logs/upstream-commit.txt`，主仓库 commit 为 `9ef92fb7e652293c9c66a713c4d937700023ea96`，下辖 `ptz_tracker`、`ptz_tracker_interfaces`、`rbwatcher_behaviors`、`robotnik_common`、`robotnik_description`、`robotnik_gazebo_ignition`（位于 `robotnik_simulation` 内）、`robotnik_gazebo_worlds`、`robotnik_interfaces`、`robotnik_sensors`、`robotnik_simulation`、`simple_person_detector`、`visualization_tutorials` 等。
- 截至 2026-11-28，`git -C src/workshop status` 显示历史已有两处针对单车案例八的最小补丁（通过容器只读挂载生效）：
  1. `src/workshop/src/rbwatcher_behaviors/src/behavior_tree_action_server.cpp`（+1 行：将 `waypoint_i` 写入黑板，支持 `equipment-inspection.xml` 读取 `{waypoint_0}`）。
  2. `src/workshop/src/simple_person_detector/simple_person_detector/detector_node.py`（+23/-3 行：增加 `hit_threshold`、`edge_margin`、`require_worker_colors` 绿衣蓝裤筛选与 `rclpy.try_shutdown()`）。
- **协同红线**：后续所有双车自主巡检、任务分配、异常检测与协同决策开发，**全部在 `practice/fleet_ws/src/station_fleet/` 与 `practice/verify.py` 中进行**，严禁再修改 `src/workshop/` 官方源码。

---

## 3. 技术架构与启动流程

### 3.1 容器化与双域隔离架构

宿主机通过 `robotnik.sh` 管理 Podman/Docker 容器：
- 基础镜像：`localhost/liang-rbwatcher:jazzy`（`osrf/ros:jazzy-desktop` + `ros-jazzy-ros-gz` + `navigation2` + `slam_toolbox` + `/ws/src` 编译产物）。
- 运行时镜像：`localhost/liang-rbwatcher:jazzy-cyclone`（额外安装 `ros-jazzy-rmw-cyclonedds-cpp`，在 `start_sim()` 中强制仅走 `lo` 回环单播发现，避免跨容器或宿主机网络干扰）。
- 隔离机制：
  - **`rb-task8`（ROS_DOMAIN_ID=43，`GZ_PARTITION=rb-task8`，`RB_SIM_ODOM=1`）**：单车全站案例八容器。在 `configure_drive()` 中降低橡胶轮摩擦（`0.01`）并注入 Gazebo `VelocityControl` 插件（`/model/robot/patrol_velocity`），由 `sim_odometry` 发布 `/robot/sim_odom` 并下发 `/robot/sim_cmd_vel`，使用 `task8-site.png`（5 cm 分辨率）+ `SmacPlanner2D` + `RegulatedPurePursuitController`。
  - **`rb-fleet`（ROS_DOMAIN_ID=44，`GZ_PARTITION=rb-fleet`，`RB_SIM_ODOM=0`）**：双车任务分配容器。使用 `DiffDriveController` 轮式里程计与各自 AMCL 定位，共享同一地图坐标系 `robot_map`，通过 `robot` 与 `robot_2` 前缀隔离各自 TF（`{robot}_odom` / `{robot}_base_link` / `{robot}_base_footprint`）与话题/动作命名空间。

### 3.2 双车平台启动时序（`platform.launch.py` + `navigation.launch.py`）

1. `robotnik.sh start fleet` 启动容器 `rb-fleet`，入口 `_platform` 执行 `prepare_platform()`：
   - 运行 `configure_drive()` 配置控制器 YAML；
   - 按需编译 `/practice/fleet_ws` 下的 `station_fleet`（`colcon build --packages-select station_fleet --symlink-install`）；
   - 创建结果目录 `/practice/results/session-fleet-XXXXXXXX` 并启动 `ros2 launch station_fleet platform.launch.py mode:=fleet ...`。
2. `platform.launch.py` 内部事件驱动链：
   - 启动 `robotnik_gazebo_ignition/spawn_world.launch.py`（变电站世界）、RViz（`namespace="robot"`，Fixed Frame `robot_map`）以及 `station_fleet/dispatcher` 节点；
   - 等待 `/clock` 后，在 `(-19, 6)` 生成一号车 `robot`；
   - 等待 `/robot/robotnik_base_control/odom` 后，相机聚焦 `robot`，启动 `robot` 的 `scan`（`pointcloud_to_laserscan`）和 `localization`（`AMCL`，`initial_xy=[0.0, 0.0]`）；
   - 等待 `/robot/amcl_pose` 后，启动 `robot` 的 `nav2` 并在 `(-19, 4)` 生成二号车 `robot_2`；
   - 等待 `/robot_2/robotnik_base_control/odom` 后，启动 `robot_2` 的 `scan` 和 `localization`（`initial_xy=[0.0, -2.0]`）；
   - 等待 `/robot_2/amcl_pose` 后，启动 `robot_2` 的 `nav2`。
3. **Nav2 私有 Overlay 与自恢复机制（`navigation.launch.py`）**：
   - `make_profile()` 在临时目录复制 `robotnik_simulation_{bringup,localization,navigation}` 并通过前置 `AMENT_PREFIX_PATH` 覆盖话题、坐标系、`AMCL initial_pose`、全局代价地图激光障碍层、`bt_navigator` 超时参数（500 ms）以及 `FollowPath` 限速（`robot`: 0.50 m/s，`robot_2`: 0.25 m/s）；
   - 通过 `TimerAction(period=4.0)` 延迟启动 Nav2 `lifecycle_manager`；
   - `navigation_process()` 监听 stdout/stderr，若检测到 `Failed to bring up all requested nodes`，触发 `SIGINT` 并延迟 2 s 重启该车 Nav2（最多尝试 3 次）。

### 3.3 模块交互架构图

```mermaid
flowchart TD
    User["操作员 / 自动化脚本<br/>(console / verify.py)"] -->|"/fleet/assign, /cancel, /switch<br/>/patrol, /trial, /inspection, /review, /status"| Dispatcher["station_fleet/dispatcher<br/>(ROS 2 调度核心节点)"]
    Config["config/station.yaml<br/>(车速/技能/出生点/路线/任务)"] --> Dispatcher
    Dispatcher -->|"choose_robot(task, candidates)"| Alloc["scripts/allocation.py<br/>(任务分配策略模块)"]
    Dispatcher -->|"save_sample(dir, skill, msg, stamp)"| Evid["scripts/evidence.py<br/>(PNG / 二进制 PCD 保存)"]
    Dispatcher -->|"NavigateToPose Action<br/>/{robot}/navigate_to_pose"| Nav1["robot Nav2 Stack<br/>(speed=0.50, skills=[visit, rgb])"]
    Dispatcher -->|"NavigateToPose Action<br/>/{robot_2}/navigate_to_pose"| Nav2["robot_2 Nav2 Stack<br/>(speed=0.25, skills=[visit, lidar])"]
    Nav1 -->|"TF2: robot_map -> robot_base_link<br/>+ /robot/bt_navigator/get_state"| Dispatcher
    Nav2 -->|"TF2: robot_map -> robot_2_base_link<br/>+ /robot_2/bt_navigator/get_state"| Dispatcher
    Nav1 -->|"arrive -> /robot/front_rgbd_camera/color/image_raw"| Dispatcher
    Nav2 -->|"arrive -> /robot_2/top_laser/points"| Dispatcher
    Dispatcher -->|"CSV 事件轨迹 + patrol report + 证据目录"| Results["practice/results/"]
```

### 3.4 编译与运行注意事项（代码审查发现）

- `practice/fleet_ws/src/station_fleet/CMakeLists.txt` 第 8–9 行显式列出安装到 `lib/station_fleet` 的可执行脚本与 Python 模块：
  - `PROGRAMS`: `scripts/dispatcher`、`scripts/console`、`scripts/task8_worker`、`scripts/sim_odometry`
  - `FILES`: `scripts/allocation.py`、`scripts/evidence.py`
  - **注意**：`equipment_patrol` 与 `photo_overview.py` 未放入 `CMakeLists.txt`，因为 `robotnik.sh` 第 130 行直接用 `python3 /practice/fleet_ws/src/station_fleet/scripts/equipment_patrol` 执行。而 `dispatcher` 是通过 `ros2 run` / launch 从 `install/station_fleet/lib/station_fleet/` 启动的，因此**任何被 `dispatcher` 导入的新增 Python 模块或新建脚本，都必须同步添加到 `CMakeLists.txt` 的 `install(...)` 中**，否则运行期会报 `ModuleNotFoundError`。

---

## 4. 功能现状核查：已验证 / 未验证 / 未实现

所有结论均基于仓库代码与 `practice/results/` 实测记录核对。

### 4.1 已实现且有实测验证证据的功能

| 功能模块 | 实现位置 | 实测验证证据 | 状态说明 |
|---|---|---|---|
| 容器构建与 Gazebo 变电站仿真启动 | `robotnik.sh`、`logs/build.log`、`logs/simulation.log` | `build.log` 27 个包编译完成；`session-fleet-gkZu7aAx`（2026-11-27）与 `session-fleet-BlfnDqPG`（2026-11-25）双车 Nav2 均正常 active | **已验证** |
| 官方案例八 4 点巡逻 + 工人检测停车跟踪 + 恢复 | `rbwatcher_behaviors`、`simple_person_detector`、`ptz_tracker` | [verify-ea984049af6d/task8/result.json](../practice/results/verify-ea984049af6d/task8/result.json)、[verify-3aa3af74bba7/task8/result.json](../practice/results/verify-3aa3af74bba7/task8/result.json) | **已验证** |
| 案例八全站单圈 8 点设备拍照 + 双列总览图 | `equipment_patrol`、`photo_overview.py`、`equipment-route.yaml`、`equipment-inspection.xml` | [verify-4c11517be59e/task8/result.json](../practice/results/verify-4c11517be59e/task8/result.json)（8 点 7 设备通过）；`equipment-patrol-b1iq7jyc/photos.csv` 8 点实拍齐全 | **已验证** |
| 双车固定路线 4 点并行巡检（PNG + PCD）+ 联合复核工单 | `dispatcher`（`Patrol`、`start_case`、`review_case`）、`evidence.py`、`station.yaml` | [verify-ea984049af6d/fleet/result.json](../practice/results/verify-ea984049af6d/fleet/result.json)、[verify-dd45ef9465c9/fleet/result.json](../practice/results/verify-dd45ef9465c9/fleet/result.json) | **已验证** |
| 单任务 `access_check` 2 秒后下线注入：动态改派 vs 静态等待 | `dispatcher`（`run_trial`、`trial_tick`）、`allocation.py` | `verify-ea984049af6d`: 动态 16.22 s（robot -> robot_2）vs 静态 27.48 s；`verify-dd45ef9465c9`: 动态 15.88 s vs 静态 25.54 s | **已验证（少量样本）** |

### 4.2 已实现但未充分验证 / 存在已知隐患的功能

1. **双车冷启动稳定性**：历史记录中多次出现 `/robot_2/bt_navigator/get_state` 未就绪导致验证失败（如 `verify-4b31264f5fe1`、`verify-9faf1311a760`），`navigation.launch.py` 已增加 `navigation_process()` 最多 3 次自动重启，但仍需在批量实验脚本中单独统计冷启动成功率与故障隔离。
2. **手动交互控制与单点补检逻辑**：
   - 控制台 `w`（`/fleet/switch` 中途换任务）、`4/5/6/7`（手动注入在线/离线）、`c`（`/fleet/cancel`、`stop_patrol`、`stop_inspection`）已编码实现，但 `verify.py` 未覆盖这些分支的自动化回归测试。
   - `dispatcher` 第 361–365 行包含巡检单点 `aborted` 后加入 `patrol.retries` 并在完成其余点位后补检一次的逻辑，尚无实测 `aborted` 回归证据。
3. **统计样本量不足**：动态 vs 静态对照仅见少数通过运行（`verify-ea984049af6d`、`verify-dd45ef9465c9`、`verify-ad3ed7de4f28`），且历史 `verify-8e243db584ab/static` 曾出现 `static 下线恢复时序异常`（实际记录显示 `offline` 20.26s -> `online` 32.26s -> `dispatch` 33.00s，需确认是否存在边界条件或偶发时钟抖动）。

### 4.3 尚未实现的功能（与五大研究目标的差距）

| 对应研究目标 | 当前代码差距（对应真实位置） | 缺失能力描述 |
|---|---|---|
| **目标 2 · 双机器人自主巡检** | `station.yaml` L20–26 与 `dispatcher` `Patrol` 类（L43–78）将路线硬编码拆分为 `robot: [p1, p2]` 与 `robot_2: [p3, p4]` | 缺少全站范围的**共享任务池**（Task Pool），无法由双车按实时状态与空间邻近性动态认领任务，覆盖点位也仍局限在出生点附近 4 个教学点，未与案例八全站设备（`equipment-route.yaml` 的 8 组设备坐标）打通。 |
| **目标 3 · 异构机器人动态任务分配** | `allocation.py` 仅 14 行单步贪心 `dist / speed`；`dispatcher` L98–100 仅接受 `"dynamic"` 或 `"static"` | 1）缺少多策略框架与可对比基线（如能力稀缺度保护、负载均衡、多任务批分配/Auction/Hungarian 等）；<br>2）`dispatcher` 对单一传感器技能未做冗余/协同扩展，且未结合车辆当前已排队负载或任务优先级评估代价。 |
| **目标 4 · 异常事件触发任务重分配** | `dispatcher` L350–355 & L371 硬编码：`job.task in self.patrol_stops` 时强制写死等待原车 `job.robot`；异常注入仅靠 `trial_tick()` 2 秒定时下线或人工服务调用 | 1）**巡检点无法跨车重分配**（即使策略为 `dynamic`）；<br>2）缺少自主异常感知与触发机制：如导航进度停滞/卡死检测、连续 `aborted` 触发换车、传感器超时（当前 15s 超时直接 `failed` 无重派）、局部障碍/人员阻塞触发绕行或换车协同；<br>3）巡检模式下单车切走或取消会调用 `skip_remaining()`（L359）直接将剩余点位标为“漏检”，缺乏接管机制。 |
| **目标 5 · 多机器人协同决策** | `start_case` / `review_case` 依赖人工输入 `v` / `n`；两套 Nav2 各自独立规划 | 1）缺少感知驱动的自动协同闭环（如一号车拍照发现疑似异常/遮挡时自动调度二号车补扫点云）；<br>2）缺少多机器人空间防冲突/窄通道让行/死锁解除决策（两车共享 `robot_map` 但局部代价地图仅靠激光互相视为动态障碍，无调度层路径/区域协调）。 |
| **科研评测基础设施** | `verify.py` 仅支持单轮顺序跑 5 种固定模式 | 缺少多策略多轮随机/多场景批量对比运行器与自动汇总报告（完成率、总耗时、等待改派时间、行驶路程、负载均衡度、冷启动失败剥离）。 |

---

## 5. 代码扩展点与架构重构建议

### 5.1 关键扩展位置清单

1. **任务分配策略层**：
   - [allocation.py](../practice/fleet_ws/src/station_fleet/scripts/allocation.py)：`choose_robot(task, candidates, ...)` 入口；可扩展多策略注册表与辅助特征计算（ETA、技能稀缺度、当前负载、历史失败惩罚）。
   - [dispatcher](../practice/fleet_ws/src/station_fleet/scripts/dispatcher) 第 98–100 行（`policy` 参数）、第 165–168 行（`retry_pending`）、第 409–449 行（`dispatch`）。
   - [platform.launch.py](../practice/fleet_ws/src/station_fleet/launch/platform.launch.py) 第 155 行（`DeclareLaunchArgument("policy", ...)`）。
2. **巡检任务池与路线配置层**：
   - [station.yaml](../practice/fleet_ws/src/station_fleet/config/station.yaml)：将 `patrol_routes` 扩展/演进为支持共享任务池（含 `skill`、`priority`、`xy`、`look_at_xy`、`aim_height` 等）。
   - `dispatcher` 中的 `Patrol` 类（L43–78）与 `queue_patrol_point()`（L206–212）、`update_patrol_report()`（L214–221）、`finish()`（L350–366）。
   - **关键耦合提醒**：目前 `Patrol.rows[key]["robot"]` 在初始化时写死，`queue_patrol_point(job.robot)` 按 `row["robot"] == robot` 查找下一站，且 `dispatch()` 第 437–439 行更新 `Patrol.rows` 时未更新 `robot` 字段。重构共享任务池时必须解耦“点位任务”与“初始绑定车辆”。
3. **异常检测与自动重分配触发器**：
   - `dispatcher` 第 142–163 行 `tick()`（1 Hz 周期循环）与第 589–593 行 `check_samples()`：适合加入 Nav2 进度超时监测（基于 `NavigateToPose` feedback 的剩余距离或位姿停滞时长）、传感器超时重试/换车、以及连续失败自动拉黑/降级健康度机制。
   - `dispatcher` 第 350–372 行 `finish()`：解除 `patrol_stops` 静态等待限制，统一按策略决定等待原车或开放给共享池重分配。
4. **多机器人协同决策模块（建议新建）**：
   - 建议新增 `practice/fleet_ws/src/station_fleet/scripts/coordinator.py`（同步注册到 `CMakeLists.txt`），承接：
     - 空间防冲突/目标点安全距离校验（两车目标或当前位置过近时做协同避让/排队）；
     - 联合复核工单自动判定或外部检测话题触发接口（如连接检测事件自动触发二号车 `aisle_scan`）；
     - 跨车接管剩余任务队列。
5. **科研实验与自动化评估**：
   - [verify.py](../practice/verify.py)：扩展批量多策略重复试验、指标提取与 Markdown/CSV 对比报表生成。

---

## 6. 变更记录

- **2026-11-28（Antigravity）**：完成全项目代码通读、历史验证结果核查与架构分析文档初版编写，建立与 Codex 的协同工作规范。
