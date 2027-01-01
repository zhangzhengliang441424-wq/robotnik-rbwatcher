# 把变电站当作可重复使用的实验环境

先想清楚一个实验里谁负责什么。以“地面照片触发无人机复核”为例，场景决定哪些位置可达，任务程序决定什么时候值得复核，分配器决定谁去，执行器负责导航或飞行。等传感器给出结果，平台再把这些结果交给下一次决策。

想先动手，按 [实验指南](EXPERIMENT_GUIDE.md) 跑一轮，再读 [两种算法接口](ALGORITHM_GUIDE.md)。原论文取送货问题的复现和变电站巡检的建模差别，见 [结果说明](PLATFORM_RESULTS.md)。

新增的[平台使用说明](LAB_PLATFORM.md)介绍了车机互选、可配置设备数量和预算。内置策略入口位于 [policies.py](../practice/oath/policies.py)，OATH 拍卖已剥离为外部插件 [oath.py](../practice/algorithms/oath.py) 与 [oath_scarcity.py](../practice/algorithms/oath_scarcity.py)（另提供无 OATH 依赖的 [demo_regret_auction.py](../practice/algorithms/demo_regret_auction.py) 示例）。离线执行真值默认使用确定性栅格导航 [grid_world.py](../practice/oath/grid_world.py)（`GridNavigation`），地图距离估计与预处理由 [estimators.py](../practice/oath/estimators.py) 统一管理（默认 `euclidean`、内置 `grid`、外部插件 [demo_clearance_astar.py](../practice/estimators/demo_clearance_astar.py) 与 [halton_oath.py](../practice/estimators/halton_oath.py)），旧版兼容路网见 [portable_graph.py](../practice/oath/portable_graph.py)。

## 先决定这次实验由谁发任务

- **只测无人机、视觉或自己的选点策略**　启动 [drone](DRONE.md)。你的程序用 [Drone](../practice/drone/client.py) 读取状态、提交观察点，再按任务编号取图和回执。也可在容器里订阅[ROS 2 相机、位姿和 TF](../practice/drone/ros_sensors.py)。该路径只安装无人机依赖。
- **测空地协同与论文算法**　用 [lab](EXPERIMENT_GUIDE.md) 读场景和任务。任务程序生成请求，分配器决定谁去，执行器分别调用移动底盘和飞控。不要同时派单给同一实例。
- **接实物前**　先用 [drone monitor](PX4.md#第一步独立检查现场计划) 只读检查。仿真套接字没有串口、解锁和任意坐标接口。飞手监督下的单点交接与带地面互锁的联合接口各自独立。

共用的[飞行计划](../practice/drone/plans/)、[飞行状态机](../practice/drone/air/flight.py)、[MAVLink 链路](../practice/drone/air/link.py)和[取图回执](../practice/drone/air/evidence.py)都在 `practice/drone`。原实验入口通过兼容路径调用同一份代码。运行时由单独进程维护飞控消息频率，算法计算可以在另一个进程里进行。请勿把图像识别、求解器或耗时的日志分析放入飞控循环。

## 一轮实验的顺序

```mermaid
flowchart TD
    A["场景配置<br/>地图、车辆、飞行计划"] --> B["初始任务表和定时事件"]
    B --> C["平台读取设备状态和回执"]
    C --> D["任务程序 decide<br/>是否新增、修改或申请取消任务"]
    D --> E["筛选可行任务与空闲设备<br/>计算路网和航程成本"]
    E --> F["分配器 allocate<br/>返回每台设备的有序任务列表"]
    F --> G["检查任务归属、能力、容量与路径"]
    G --> H["地面执行器<br/>Nav2、拍照或激光扫描"]
    G --> I["飞行执行器<br/>PX4、稳定取图、返航与降落"]
    H --> J["核对执行令牌和传感器证据"]
    I --> J
    J --> C
    J --> K["结束后核验、归档、比较"]
```

一次分配可以让不同设备同时动起来。设备完成一项后，平台即可安排下一项。其他设备正在执行的任务由原来的执行令牌保留。执行令牌是本次派单的唯一编号，便于把迟到的结果与当前任务区分开。

### 对照一条实际记录

打开 [11 项动态巡检的事件文件](results/gazebo-dynamic/events.jsonl)，搜索 `P06`。它第一次交给二号车。场景在第 2 秒让二号车下线，调度器申请取消，地面执行器确认中断。只有收到确认，P06 才可以回到候选池。恢复后，二号车先完成其他任务，再以新令牌完成 P06。即使一号车空闲，也不能给它一项要求激光扫描的任务。

再打开 [四项接力](results/gazebo-review/)。初始表只有 G08 和 L01，另外两项由程序根据已验证的回执追加。在同一套接口上，可以把“收到地面照片就复核”换成“图像模型判为可疑才复核”。该实验研究的是任务生成逻辑。研究分配器时应固定这个逻辑和它的模型版本。

## 代码地图

| 关注什么 | 对应代码 | 这层管什么 |
|---|---|---|
| 选择实验、做对照 | [lab.py](../practice/oath/lab.py)、[batch_plan.py](../practice/oath/batch_plan.py) | 命令参数、预览、单步、种子和批次组合 |
| 场地和设备 | [场景文件](../practice/experiments/scenes/)、[station_config.py](../practice/oath/station_config.py)、[station.yaml](../practice/fleet_ws/src/station_fleet/config/station.yaml) | 统一地图坐标、起点、速度、可用传感器和观察点 |
| 协同目标 | [选点说明](SHARED_GOALS.md)、[shared_goal.py](../practice/oath/shared_goal.py) | 把设备选择解析为同一设备的地面任务和具名空中观察点。启动前可选，开始后锁定 |
| 已知任务和突发事件 | [实验配置](../practice/experiments/)、[scenario.py](../practice/oath/scenario.py) | 读取初始 CSV，按实验开始后的秒数注入事件 |
| 传感器触发的决策 | [program.py](../practice/oath/program.py)、[任务程序](../practice/oath/programs/) | 受信任本地程序的版本、提议、超时与过期结果 |
| 分配和路线 | [policies.py](../practice/oath/policies.py)、[allocation_api.py](../practice/oath/allocation_api.py)、[独立分配器](../practice/algorithms/) | 内置算法、对外快照和整批方案验证 |
| 移动成本 | [grid_world.py](../practice/oath/grid_world.py)、[estimators.py](../practice/oath/estimators.py)、[routing.py](../practice/oath/routing.py)、[独立预处理插件](../practice/estimators/) | 确定性栅格真值、可插拔距离估计器、地面巡检 MILP 与空中单观察点往返（旧版 `roadmap: upstream` 保留 [station_roadmap.py](../practice/oath/station_roadmap.py)） |
| 现场联合互锁 | [air/interlock.py](../practice/drone/air/interlock.py) | 根据飞控状态限制地面任务，分配计算后复查，等待停车确认和人工恢复 |
| 任务状态与归属 | [inspection.py](../practice/oath/inspection.py)、[session.py](../practice/oath/session.py) | 任务状态、在线状态、执行令牌、中断重派与回执核验 |
| 地面设备 | [oath_station](../practice/fleet_ws/src/oath_fleet_planner/scripts/oath_station)、[dispatcher](../practice/fleet_ws/src/station_fleet/scripts/dispatcher) | ROS 2 适配、控制权、Nav2 和实测传感器采样接口 |
| 独立派飞 | [console.py](../practice/drone/console.py)、[runtime.py](../practice/drone/runtime.py)、[records.py](../practice/drone/records.py) | 仿真会话、按任务编号提交和取消、相机与飞行记录核验 |
| 空中设备 | [air/](../practice/drone/air/)、[companion.py](../practice/oath/companion.py) | 飞行计划、坐标换算、MAVLink 遥测、状态机、相机、落地确认 |
| 实验环境 | [demo.py](../practice/oath/demo.py)、[model_air.py](../practice/oath/model_air.py)、[gazebo/](../practice/oath/gazebo/) | 离线回放、软件在环、容器生命周期和共用物理世界 |
| 结果 | [records.py](../practice/oath/records.py)、[check_live.py](../practice/oath/check_live.py)、[archive.py](../practice/oath/archive.py)、[comparison.py](../practice/oath/comparison.py)、[reporting.py](../practice/oath/reporting.py) | 进度、证据、可移动归档、同条件统计与可展开的时间线 |

`robotnik.sh` 保留原先的环境管理、课堂演示和命令入口。新增算法一般只改 Python 或 YAML。批跑、首轮预览、归档和统计的主体逻辑都在 Python 里。新建一篇论文的对照组，可以直接从 [first_fit.py](../practice/algorithms/first_fit.py) 开始，不必为每个实验复制一个启动脚本。

## 分层以后需要遵守的几件事

### 任务、分配与控制分开

- `decide(snapshot)` 可以提出新增任务、修改优先级或取消某个正在执行的任务。相机与点云通过证据路径传入。它不能直接把任务写成完成。
- `allocate(snapshot)` 返回各台设备的有序列表。平台会一次性验证整份方案。重复、越权、不可达、超过容量或含有错误任务编号时，本轮方案不会部分落地。已开始的任务继续收取回执。
- 地面成本来自对齐后的 `robot_map`，地面任务可以串联。无人机按具名观察点计算一个闭合航程，不能在地面路网上找最近节点代替飞行。当前每架次只处理一个观察点。
- 传统课堂控制台和 OATH 调度器共用地面执行器。只有当前持有控制权的一方可以派单。释放前先暂停新任务并等到现有动作结束。无人机另有独立的进程、飞控链路与授权条件。

### 不同执行环境各自回答不同问题

离线模型适合快速筛选方法。独立 SIH 检查飞控流程。共用 Gazebo 才能观察同一座场景内的两车一机运动、相机与点云。图像算法依赖真实取样文件时请选择相应后端。真实设备要另走 [现场验收流程](PX4.md)，批量实验命令不接现场串口。

### 对照实验要记录实际发生的任务

任务程序可能因不同方法拍到不同照片，产生不同数量或优先级的补检任务。比较器还会检查最终任务集合、输入摘要、程序、执行平台、种子和数值环境。条件不同的场次会拆开。批量统计只纳入同一种子下各方法全部可核验、条件可配对的样本。未通过的场次保留失败原因。研究“检测加调度”的端到端效果时，应另设一份带标注的测试集，同时衡量漏检、误检、重复访问和总成本。

## 代码审阅后建议的下一步

| 顺序 | 目前的约束 | 下一项可以验收的工作 |
|---|---|---|
| 1. 固定基线 | 教学样例用两个种子。[补充实验](PLATFORM_RESULTS.md) 已覆盖 20 个新的路网种子。另有[一组固定到点规则的定位对照](results/localization/)，地图仍只有一张 | 固定主指标，扩大任务规模和地图种类，保存失败样本。按定位模式重复采样，分开报告定位偏差和停车误差 |
| 2. 加入你自己的算法 | 任务或分配回调有时间限制，进程分离不能隔离不受信任的代码 | 先用独立分配器复现一组已有结果。深度模型在回调间缓存权重，记录推理延迟与超时率。模型权重另记哈希 |
| 3. 把感知与任务指标接起来 | 当前图像例子只看对比度，任务成功只表示采样和回执有效 | 给同一设备准备不同视角、遮挡和缺陷标签，比较固定复核、阈值触发和模型触发 |
| 4. 加强跨平台部署 | 地面 `dispatcher` 仍混有课堂任务、导航、采样与控制权处理。部分脚本依赖工作坊的两车命名和文件挂载 | 先给现有 ROS 服务写契约测试，再拆出地面运动、采样和执行状态三个模块。保持原控制台和三种对照方式可用 |
| 5. 扩展空域与车队 | [离线模型](LAB_PLATFORM.md) 可配置多机，Gazebo 仍为单机、固定停机点和已勘察直线航段。没有通用的多机避碰和动态净空模型 | 为设备建立唯一标识和时空资源预约，加入限行区、续航、起降点占用与冲突案例。先验收同场仿真，再做硬件在环和隔离试飞 |

建议下一篇论文先选**任务分配**或**动态补检**中的一个问题。第一个实验固定地图、任务、飞行计划和种子，只替换一个函数。写出“我更快了多少、代价是什么、哪些情况下失败”之后，再扩大实验变量。

## 改动后怎样验证

先在项目根目录完成 `setup`。选一个新目录，在宿主机运行。

```bash
bash robotnik.sh test --out practice/results/check-01
```

核对 `rviz.json`、`dynamic.json` 和 `comparison/report.html`。其中 [RViz 测试](../practice/oath_review/test_rviz_viz.py) 验证默认无路网快照输出为空标记、并通过 `--estimator halton_oath` 与 [11 项记录](results/gazebo-dynamic/) 构造同时包含障碍、分簇、紧急任务、队列和空中航迹的测试画面（`roadmap_nodes`、`roadmap_edges`、`planner_hud` 等中性图层）。它混合了不同时间的信息，专门检查图层和几何，实际时序请看 [原始事件](results/gazebo-dynamic/events.jsonl)。这一步不需要安装 ROS。

已按[仿真指南](PX4.md)启动 `fleet` 并确认就绪时，可另开终端进入容器。

```bash
bash robotnik.sh shell fleet
```

以下两项在**容器内**执行。第一项在临时目录中生成两台车的 Nav2 文件，逐项比对定位、到点参数和旧版默认值。第二项把刚才导出的测试画面编码成 ROS 消息后再解码，检查标记、颜色和坐标。两项都不向机器人发送指令。

```bash
python3 -B /practice/oath_review/check_navigation_profiles.py
python3 -B /practice/oath_review/test_rviz_viz.py --ros \
  --snapshot /practice/results/check-01/rviz-input.json --out /tmp/rviz-ros.json
```
