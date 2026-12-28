# 变电站巡检 · 双车任务分配实验

> 这一页保留原双车课堂实验。研究新算法时可以从 [分步实验](../docs/EXPERIMENT_GUIDE.md)、[空地同场仿真](../docs/PX4.md) 或 [仓库首页](../README.md) 进入。

**研究问题**　同一项变电站通道巡查，执行车辆临时下线时，继续等它恢复，还是把任务交给另一台车？在相同出生点、任务点和下线时间下，比较完成情况和总耗时。

## 在本机启动和管理

打开 Ubuntu 桌面终端，进入项目目录。以下 `robotnik.sh` 命令都在这个目录执行。

```bash
cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
```

| 操作 | 官方 Task 8 单车行为树 | 自建双车调度 |
|---|---|---|
| 启动 Gazebo 与 RViz | `bash robotnik.sh start task8` | `bash robotnik.sh start fleet` |
| 查看就绪状态 | `bash robotnik.sh status task8`，两个导航节点应为 active | `bash robotnik.sh status fleet`，两车应有坐标且 nav=True |
| 派任务 | `bash robotnik.sh mission` | `bash robotnik.sh console`，输入 p 开始巡检 |
| 查看实时日志 | `bash robotnik.sh logs task8` | `bash robotnik.sh logs fleet` |
| 停止该场景 | `bash robotnik.sh stop task8` | `bash robotnik.sh stop fleet` |

两个容器分别使用 ROS 域 43 和 44，各有自己的 Gazebo 世界、时钟和日志，可同时打开并独立启停。二号车冷启动时如果 Nav2 生命周期切换失败，管理脚本会单独重试该车的 Nav2，最多三次启动尝试。场景日志和双车实验的采集文件在本项目 `practice/results/session-task8-…/` 或 `session-fleet-…/`。在日志终端按 Ctrl+C 可退出查看，双车操作台按 q 可退出菜单。

### 案例 8 · 全站单圈设备拍照

本机可双击桌面的「案例八 · 变电站巡检」直接派发任务。进度窗口会显示启动状态、当前点位和照片路径，任务结束后按回车关闭。

在项目目录执行 `bash robotnik.sh mission`。这条命令会启动或复用单车仿真，等待导航就绪，然后按北侧、东侧、南端、西侧、北侧的顺序巡检一圈。默认 8 个拍摄点覆盖工作坊场景中的 7 个电气设备模型组。最后一个点从另一侧拍摄北区设备。到点后，车头朝向设备，顶部云台按目标的位置与高度调整水平角和仰角。确认车已停稳、云台关节已对准，持续至少半个仿真秒后保存一张新图像。照片写入成功后才向下一个点出发，最后一张保存后任务结束。

每次运行都在本项目 `practice/results/equipment-patrol-…/` 下新建目录。每完成一个拍摄点就更新同目录的 `photos-preview.jpg`。总览每行两张，图下注明巡检顺序、点位编号、设备名。各点 PNG 在带顺序号和点位编号的子目录中，`photos.csv` 记录设备、目标坐标、实际拍摄位置、朝向、图像时间戳和相对文件名。`route.yaml` 保存当次路线。中途失败会在当前点重试一次，并保留已经拍到的照片。

**修改拍摄点**　编辑 [equipment-route.yaml](fleet_ws/src/station_fleet/config/equipment-route.yaml)。按行排列巡检顺序，复制一行即可增加点位。`id` 需要唯一，`xy` 是停车点，`look_at` 是所拍设备的平面坐标，两者均以出生点为原点、单位米。`aim_height` 是要拍摄的部位离地高度，单位米。`equipment` 是照片索引上的名称，`model` 是场景模型名。下一次执行 `mission` 即会重新读取路线。若要运行工作坊原版的四点巡逻与人员跟踪，可用 `bash robotnik.sh mission --workshop`，从新世界开始可重演工人出场。RViz 默认显示巡检用的顶部相机画面，在 Displays 中勾选 WorkerDetection 可以查看人员检测框。

单车演示以模型出生点为地图原点，用 Gazebo 的实测位姿发布 `/robot/sim_odom`。Nav2 使用按变电站碰撞模型生成的 5 cm 栅格地图、激光障碍层、Smac 2D 规划器和 Regulated Pure Pursuit 控制器。Gazebo 速度插件单独接收底盘速度指令，并采用低摩擦轮胎配置，避免仿真底盘在航点转向时受轮速控制器干扰。仿真场景将和地平面重叠的道路底模下移 4 cm，使模型轮胎能够越过原本卡住底盘的网格接缝。这个配置用于验证行为树和传感器流程。双车使用各自的轮式里程计和 AMCL 定位。

本地演示调整了官方工人模型的行走路线，并给 HOG 检测框增加绿色上衣和蓝色裤子的筛选条件，适用于这个仿真角色。要用工作坊原始人物路线，可在启动时加 `worker:=workshop`。官方四个目标及行为树定义保存在 [Workshop README](../src/workshop/README.md#task-8--autonomous-inspection-with-behavior-trees) 和 [任务参数](task8-goal.yaml)。

### 用 VS Code 改路线和行为树

在项目根目录执行 `code .`，这样同一窗口能打开 `robotnik.sh`、`practice/` 和官方源码 `src/workshop/`。在 VS Code 的集成终端运行 `bash robotnik.sh mission` 即可执行当前配置。

| 想改的内容 | 打开的源文件 |
|---|---|
| 巡检点顺序、停车位置、镜头目标和设备名 | [equipment-route.yaml](fleet_ws/src/station_fleet/config/equipment-route.yaml) |
| 到达每个点后按什么顺序执行动作 | [equipment-inspection.xml](fleet_ws/src/station_fleet/config/equipment-inspection.xml) |
| 如何派发点位、判定停稳、控制云台、触发拍摄 | [equipment_patrol](fleet_ws/src/station_fleet/scripts/equipment_patrol) |
| 照片总览的布局与文字 | [photo_overview.py](fleet_ws/src/station_fleet/scripts/photo_overview.py) |

默认每个点单独执行一次树，`{waypoint_0}` 表示本次派发的停车位姿。`Sequence` 先执行 `NavigateToPose`，到达后再用 `TriggerService` 调用 `/equipment_patrol/capture`。这项服务会等停车、云台对准并保存图像；任务调度器确认已有照片才进入下一点。编辑 YAML、XML 或上述 Python 文件后保存，等本轮结束，再执行 `bash robotnik.sh mission`，新一轮会读取修改。

例如，要让导航失败时在当前点再试一次，可以用下面的片段替换 XML 中原来的 `NavigateToPose` 那一行，后面的拍照节点保留原位。这里两次包含第一次尝试。调度脚本另外还会在单点任务失败时重试一次。

```xml
<RetryUntilSuccessful num_attempts="2">
  <NavigateToPose goal="{waypoint_0}" action_name="/robot/navigate_to_pose"/>
</RetryUntilSuccessful>
```

如果要新增 C++ 行为节点，节点实现在 [rbwatcher_behaviors](../src/workshop/src/rbwatcher_behaviors/)，在 [behavior_tree_action_server.cpp](../src/workshop/src/rbwatcher_behaviors/src/behavior_tree_action_server.cpp) 里注册 XML 使用的名称，新源文件加入该包的 CMakeLists.txt。修改 C++ 后，在本轮结束时进入容器编译：

```bash
bash robotnik.sh shell task8
```

在容器终端执行：

```bash
cd /practice/fleet_ws
colcon build --base-paths /opt/rb-behaviors --packages-select rbwatcher_behaviors --cmake-args -DBUILD_TESTING=OFF
exit
```

编译成功后，在宿主机项目目录执行以下命令，让新进程加载编译结果。

```bash
bash robotnik.sh stop task8
bash robotnik.sh mission
```

### 自动实测

`bash robotnik.sh verify task8` 在新世界运行单圈设备巡检，逐张解码 PNG，并核对路线顺序、拍照位置、朝向和图像时间戳。每轮结果在 `practice/results/verify-…/task8/result.json`，照片存放在同目录的 `equipment-patrol-…/`。运行 `bash robotnik.sh verify` 会再测试双车巡检与复核、动态改派、静态等待。`bash robotnik.sh verify workshop` 可单独复测原版案例的停车跟踪和恢复巡逻。

## 按 p 做一次双车变电站巡检

双车操作台输入 `s`，确认两车在线、有位置、导航已就绪。输入 `p` 并回车派发一轮巡检。两台车并行执行各自路线，到每个点停车、转向、采集，保存成功后自动去本路线下一点。

| 车辆 | 第一站 | 第二站 | 该轮产物 |
|---|---|---|---|
| 一号相机车 | P1 拍设备构架正面 | P2 从侧面再拍设备区 | 两张 PNG |
| 二号激光车 | P3 扫通道入口 | P4 扫通道内侧 | 两份 XYZ 点云（PCD） |

按 `s` 可看各点进度。双车都结束后，在 `practice/results/session-fleet-…/patrol-…/report.csv` 看点位、执行车、采集结果和证据文件。任一路线导航或采集失败，会标记该点和该路线余下点位为漏检，另一台继续。中途按 `w` 可换走正在工作的车辆，或按 `c` 再选 `p` 停止整轮。菜单 9 的工单仍在等你看图时，请先按 n 结单，或用 c、9 撤单。

## 设备区人工复核工单

在操作台按 `s` 确认双车均显示坐标和 `nav=True`，然后按 `9`。E01 是实验用的设备区编号。两台车使用不同的观测点，停车时车头都朝向同一个设备参考点。

1. 一号车到相机观测点，留存一张带采样时间的 PNG。等 `s` 显示“照片已保存”。按状态里给出的工单编号，在 Ubuntu 文件管理器的本项目 `practice/results/session-fleet-…/inspection-…/` 目录打开照片。
2. 你担任值班员。照片足够回答本次巡检问题时按 `n` 结单。需要另一种观测时按 `v`。例如视线受遮挡，需要留存通道侧的三维几何。第一次练习可以主动选复核，观察交接。
3. 复核请求会唤起二号车。它从第二观测点采一帧点云，将有限 XYZ 点以 PCD 格式放入同一工单目录。CSV 的 evidence 行记录车辆、时间、坐标系和文件路径。设备缺陷由人工判断，点云是一次现场采样。
4. 中途换任务按 `w`，再选正在工作的车与新任务。原车结束当前动作后接受新目标。切走正在执行工单步骤的车会撤销该单，已经保存的照片仍可查看。若工单正等你看图，按 `c` 再选 `9` 撤单即可。需要单独操作车辆时用 `1`（巡查）、`2`（相机测试）、`3`（激光测试）。

## 用菜单 8 做分配策略对照

1. 在双车操作台输入 **s** 并回车。两台车都显示 `idle`、`nav=True`，而且 `xy` 有数字，表示可以开始。等待导航加载期间可以再次输入 s。
2. 输入 **8**。系统把通道巡查交给预计最快的车。Nav2 接受目标约 2 秒仿真时间后，该车在调度器中下线，12 秒后恢复。标准轮次中持续观察，输入 s 随时查状态。
3. 动态策略会在原任务确认取消后重新选车；两车起始状态正常且另一台就绪时，可看到另一台接手。若无合适车辆，任务会等待。用 `access_check: succeeded (...)` 确认最终到达，若是 `aborted` 则把该轮记为失败。
4. 为了比较，从相同出生点重开世界。退出双车操作台后，执行 `bash robotnik.sh stop fleet` 和 `bash robotnik.sh start fleet policy:=static`，再用 `bash robotnik.sh console` 打开操作台。仍按 s、8。这次任务固定给原车，在它恢复后继续。两种策略分别从新世界开始，不要在上轮终点直接重测。

每次启动在本机项目的 `practice/results/session-fleet-…/` 生成一份带策略名的 CSV。对同一任务比较以下三项：

| 观察量 | 如何从 CSV 得出 |
|---|---|
| 最终是否完成 | 找最后的 `result`，检查是否为 `succeeded` |
| 任务总耗时 | 最终成功的 `result` 时间减首次 `dispatch` 时间，单位为仿真秒 |
| 事件后的等待时间 | 下线后下一次 `dispatch` 时间减 `offline` 时间；两行车名可看出谁接手 |

下线表示暂时不能接受任务，由调度器取消进行中的导航。标准实验不关闭 Gazebo 里的模型。两台车都是 RB-Watcher，通过速度（0.50、0.25 m/s）和任务能力模拟异构。菜单 2 的拍照任务仅一号车能做，菜单 3 的扫描任务仅二号车能做，收到到点后的图像或点云才算成功。菜单 4–7 可以在自由练习中手动注入或解除下线事件。

## 想改算法时看哪里

`fleet_ws/src/station_fleet/config/station.yaml` 定义车速、巡检能力及目标点。`fleet_ws/src/station_fleet/scripts/dispatcher` 的 `dispatch()` 按能力筛选，然后调用同目录 `allocation.py` 的 `choose_robot(task, candidates)`。在这里写你的选车算法。输入含任务编号、技能、目标点和各候选车的位置、速度与能力，输出一个候选车编号。默认按直线距离除以速度选择；`finish()` 和 `retry_pending()` 处理事件后的等待与改派。要系统了解实验流程，可打开 [实验指南](../docs/EXPERIMENT_GUIDE.md)，或者 [Robotnik 官方 Workshop](https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop)。
