# 在变电站里加入 PX4 多旋翼

**只需要在电站飞 X500、写自己的 Python 或订阅相机**　从[无人机入门](DRONE.md)开始，使用 `drone setup`、`drone start` 和 `drone fly`。不需要 OATH 和求解器。[两次飞行实测](results/drone-station/)附原图、轨迹和复核步骤。

本页前两节针对同时给车机分配任务的[实验平台](EXPERIMENT_GUIDE.md)，第 3、4 节介绍共用的坐标、伴随计算机与实机前置检查。所有命令都在仓库根目录运行。下表前三行仅用于仿真。

| 要验证的内容 | 入口 | 地面执行 | 空中执行与证据 |
|---|---|---|---|
| 任务时序、分配器、种子 | `lab run air-ground` | 路网估时 | 飞行模型和模拟回执 |
| PX4 链路与飞行状态机 | `lab run review --backend sitl --program practice/oath/programs/ground_air_review.py` | 路网回放 | PX4 内置 SIH 仿真，4 m，高度与位置遥测 |
| 相机、Nav2、同一时钟和物理世界 | `lab run air-ground --backend gazebo` | 两辆 RB-Watcher | PX4 驱动 Gazebo X500，11 m，带真值和下视照片 |
| 现场部署前检查 | `drone monitor` 或已有的 `air-status` | 可不接车 | 仅检查计划或被动读取串口 |
| 受监督的单次交接 | `drone handoff` 或联合实验 `air-field` | 独立或接自有 ROS 站 | 现场飞手起飞，授权指定观察点，V4L2 图像和遥测 |

**验证范围**　前三层和虚拟串口已运行。没有接触实体飞机、真实相机或现场车辆。现场部分是待台架验证的伴随计算机实现，不能依据仿真结果直接进入带电变电站作业。

想在地图上点选检查设备，可以先读 [RViz 共享目标指南](SHARED_GOALS.md)。该交互只用于仿真。飞行点由计划提供，算法负责派单。

## 1. 先在同一座变电站复现

推荐 Ubuntu 24.04 x86-64，Python 3.12，Git，`python3-venv`，Podman 或 Docker 二选一。用当前账号确认 `podman info` 或 `docker info` 正常。两者都有时优先 Podman。首次编译涉及 ROS 2 Jazzy、Gazebo Harmonic、Robotnik workshop 和 PX4 源码，请预留多 GB 网络流量及充足的镜像、编译和日志空间。使用图形界面还需要 Ubuntu 桌面和 X11 凭据。

```bash
bash robotnik.sh oath-setup --gazebo
```

这一步准备巡检依赖、地图及容器镜像，编译 PX4 v1.16.2，将飞控、模型和专用 Python 依赖放进 `.run/px4-gazebo`。首次获取会访问 GitHub、镜像站、Ubuntu、ROS、PyPI 及 Gazebo Fuel。若此前构建过旧镜像，确认已按 [workshop 补丁说明](../patches/workshop/README.md) 更新，并运行 `bash robotnik.sh build`。已准备好模型时无需每次编译。

容器构建定义见[镜像和存储说明](../containers/)。Docker 使用 VFS 时，准备命令会自动从 Jazzy Core 构建所需环境。启动时仍需为容器文件系统预留空间。该说明也列出了可信代理下的公共证书配置。

如果换了一份工作区，或容器镜像已被清理，可以重新运行 `oath-setup --gazebo`。准备命令会分别检查工作坊挂载文件、两个容器镜像、[固定版本](../practice/drone/px4-revisions.txt) 和 PX4 模型文件。镜像缺失时会恢复镜像。已通过检查的飞控包可以复用。若需重编，先在 `.run/px4-build.*/new` 构建并检查，成功后才切换。上一版保存在同目录下的 `previous`。文件检查不能代替飞控自检或实飞验收。

### 预览这套世界的任务成本

```bash
bash robotnik.sh lab plan air-ground --backend gazebo --mode oath
```

即使还没有装容器和飞控，也可以在普通 `oath-setup` 后做这一步。预览只读取共享世界的飞行计划。A08 的往返估时比 4 m 的独立仿真高 14 秒，来自爬升和下降各增加的 7 m。实际飞行还要等待模式切换、稳定悬停、拍照和上锁。

### 自动跑一轮，结束后慢慢看

确保没有其他 `rb-fleet` 实验。使用尚不存在的输出目录。

```bash
bash robotnik.sh lab run review --backend gazebo --mode oath \
  --program practice/oath/programs/image_review.py --out practice/results/camera-review
```

程序会冷启动专用无窗口场景，等导航与飞控就绪，自动开始实验，结束后释放调度权并关闭本轮容器。若已有同名实验，会拒绝接管。它会打印原始目录，旁边的 `camera-review.log` 记录启动与 ROS 服务调用。成功后，下面两条命令分别回放决策和核验结果。

```bash
bash robotnik.sh lab trace practice/results/camera-review --step
bash robotnik.sh lab check practice/results/camera-review --expect G08 L01 A08 R08
```

`--expect` 用于要求实际任务集合与给定编号完全一致，避免任务程序漏掉应当生成的任务。先找 `G08` 完成，再找 `A08` 和 `R08` 如何出现。示例依据图像灰度标准差调整优先级，具体值在原始目录的 `algorithm.log`。这是为演示接口选择的简单规则，不能据此判断设备故障。若只想看一个已有样例，可以直接打开 [四项接力](results/gazebo-review/) 或 [含中断的 11 项实验](results/gazebo-dynamic/)。

熟悉后，保留相同场景，批量跑原来的三种对照。每轮完整重启世界，耗时明显多于离线模型，仿真时间可能慢于墙上时钟。

```bash
bash robotnik.sh lab batch air-ground --backend gazebo \
  --modes euclid_nearest dijkstra_nearest oath --seeds 42
```

批跑输出目录含每轮的独立日志、归档和汇总报告。失败时保留原始记录和错误，先查 `*.log`、`status.json`、`flight/gazebo/px4.log`，再换新目录重跑。不支持在飞行中按回车暂停仿真，使用 `trace --step` 做事后分析。

### 小车用哪种定位

`lab run` 和 `lab batch` 可加 `--localization amcl` 切换地面定位。默认 `truth` 把 Gazebo 真值位置提供给导航。两种设置都先确认双车位姿、仿真时钟和平台配置，AMCL 还要收到两车定位估计。额外的只读进程记录 Gazebo 位姿和地图 TF，定位结果不改变 PX4 的飞行坐标。参见[定位对照实验](EXPERIMENT_GUIDE.md#单独验证小车的定位)。

小车的到点规则独立选择。`lab` 的 `--arrival position` 是默认值，Nav2 位置容差 0.30 米，规划器目标容差 0.15 米，无车头要求。`--arrival pose` 要求 0.20 米与 0.18 弧度，规划器目标容差 0 米。它们不改变空中到点条件。手工 `start fleet` 可指定 `arrival_check:=position` 或 `arrival_check:=pose`。手工启动省略参数时沿用旧演示的 `auto`，长路线仿真使用真值时只检查位置，使用 AMCL 时还检查车头，普通课堂短路线保留原配置。

每轮保留 `localization.csv`、`localization.json` 和 `attempt_positions.csv`。`lab check` 根据原始位姿和任务事件重新计算定位统计。两次定位时间相差超过 0.20 秒的样本不计算定位误差。汇总表中的 `ground_m` 来自调度器接收的定位轨迹，`gazebo_ground_m` 来自场景中的真实轨迹，采样频率和起止点也可能影响两者之差。`worst_ground_p95_m` 是两台车各自第 95 百分位定位误差中的较大者。

### 自己控制实验的开始与结束

**第一步**，启动场景。为了把定位误差与分配算法分开，这里先用仿真真值定位。无桌面的电脑在行尾加 `gui:=false rviz:=false`。

```bash
bash robotnik.sh start fleet px4:=true truth_map_tf:=true
bash robotnik.sh status fleet
```

**第二步**，接入调度器并保持这个终端运行。选择一个实验。第一条复现动态中断，第二条用一个独立的分配器和任务程序做空地接力。

```bash
bash robotnik.sh oath-gz --scenario air-ground --mode oath
```

```bash
bash robotnik.sh oath-gz --scenario review \
  --allocator practice/algorithms/matching.py \
  --program practice/oath/programs/ground_air_review.py
```

**第三步**，另开终端。看到第一终端提示 `OATH lease acquired` 后，等 `robot`、`robot_2`、`uav_1` 的 `ready` 均为真，再启动。可重复查询状态。

```bash
bash robotnik.sh oathctl status
bash robotnik.sh oathctl start
```

**第四步**，实验结束后先暂停新派单。确认没有活动任务、飞机已经落地并上锁，再释放调度权。`pause` 不会在空中急停或冻结已有飞行。

```bash
bash robotnik.sh oathctl pause
bash robotnik.sh oathctl status
bash robotnik.sh oathctl release
```

看到释放成功后，在调度器终端按 Ctrl+C。最后关闭仿真，用终端打印出的原始实验目录执行 `lab check`。

```bash
bash robotnik.sh stop fleet
```

## 2. 只验证飞控时，使用独立 PX4

还需要 C/C++ 编译工具链、`make`、`python3-dev`、`libxml2-utils` 等 PX4 构建依赖。下面是另一套构建，安装在 `.run/PX4-Autopilot` 和 `.run/px4-env`。它和 Gazebo 模型互不覆盖。

```bash
bash robotnik.sh oath-setup --sitl
bash robotnik.sh lab run review --backend sitl \
  --program practice/oath/programs/ground_air_review.py
bash robotnik.sh oath-test --sitl
```

SIH 在确认飞控就绪后开始实验计时，由 PX4 自己计算机体运动。它没有变电站碰撞场景和相机。独立飞控只连接本次派生的本机进程，使用实例 7。要让两辆真正在 Gazebo 内运动的车与独立飞控一起交换任务，先启动普通 `fleet`，将上面交互流程中的 `oath-gz` 换成 `oath-air`。这时地面和空中经过不同的仿真时钟，不能据此评估空间避碰，也不要与同场用时混算。

## 3. 理解坐标和完成条件

- 共用世界有两辆车和 `uav_1`，型号为 `x500_mono_cam_down`。仅开启 `px4:=true` 时，物理步长从 20 ms 调为 4 ms。下视相机采用 640×480、5 Hz。
- 地图坐标 `robot_map = world + (19, -6)`。仿真停机点在地图 `(-3, 1)`，即世界 `(-22, 7)`。场景给定两个具名观察点 [N08 与 N01](../practice/drone/plans/air-gazebo.json)。`map_yaw_deg` 表示地图 +X 轴从正东逆时针转过的角度。PX4 使用北、东、下（NED），升高时相对下向坐标为负。
- 每架次从停机点出发，到达一个指定观察点，稳定悬停、取图、返回、降落。接力任务等待落地和上锁确认。到达目标坐标不足以让平台记为完成。
- 新运行的 `flight/simulator.json` 记录 PX4 可执行文件与机型文件的摘要。同场仿真另记模型和模型源版本。`run.json` 保存这个文件的 SHA-256，比较器会检查它。
- 飞控估计位置与 Gazebo 模型真值分别记录。核验还会检查任务编号、执行令牌、观察点、计划摘要和图像文件。每个任务的原始图在 `flight/<令牌>/frame.png`，回执为同目录 `observation.json`。
- 这里用已知往返线段和柱形禁入区做几何检查。没有在线三维建图、细导线检测、动态避障或自动勘察净空。联动有任务层面的协作，飞行控制仍由 PX4 执行。图像只证明相机成功取样，是否看清目标要另行评测。

## 4. 如何把研究程序接到伴随计算机

PX4 保留姿态、速度和位置闭环。用户算法运行在 Linux 伴随计算机。可将经过审查的单文件 Python 程序用 Git 同步到这台机器，再用 `algorithm install` 固定版本。飞控无需烧写论文代码。参见 [算法接口](ALGORITHM_GUIDE.md)。

| 你要研究的环节 | 可用的接口 |
|---|---|
| 看一张照片后决定要不要补检 | `decide(snapshot)` 提交任务或调整优先级 |
| 多机分配、拍卖、图优化、学习策略 | `allocate(snapshot)` 为每台空闲设备返回有序任务列表 |
| 轨迹优化、低层控制律、连续避障 | 需要新建控制适配器，在仿真中单独检验。当前两个回调只处理任务 |

回调由独立进程执行，当前实现只适合自己信任的代码。进程隔离有助于处理阻塞和异常，但没有文件系统和网络沙箱。请勿在连接飞控的账号下直接运行来源不明的论文仓库。算法只需提出具名观察点，位置、速度、航高、禁入区与飞控模式由经过检查的计划和执行器处理。

### 在电脑上先走通程序和协议

若仅检查无人机一侧，可用 `bash robotnik.sh drone setup --host` 后执行 `bash robotnik.sh drone test --bench`。这个[独立虚拟串口测试](../practice/drone/tests/handoff_bench.py)覆盖 `drone handoff`，不启动调度算法。

联合调度程序另需实验环境。做过 `oath-setup` 后，可以在 Linux 上单独试跑[合成测试](../practice/oath/tests/companion_bench.py)。不接相机或飞控，也不需要启动 ROS。请在没有高负荷仿真的时候运行，以便检查实时链路时限。

```bash
.run/oath-env/bin/python practice/oath/tests/companion_bench.py
```

测试创建自己的伪终端，模拟飞手已经悬停，使用测试图代替相机。它通过伴随计算机入口加载 [single_view.py](../practice/oath/programs/single_view.py) 和 [matching.py](../practice/algorithms/matching.py)，只授权 N01。结果会核对程序摘要、目标、MAVLink 命令、降落确认和许可锁定。飞行位置按设定点直接反馈，无法反映动力学、飞控估计器误差和真实相机延迟。临时生成的模拟回执随测试目录销毁。

再接入一个[模拟的地面端](../practice/oath/tests/joint_peer.py)。它使用联合接口的本地套接字，车辆位置使用模拟值，照片和点云来自同场仿真归档。观察派单顺序 `one_view → G08、L01`。飞行期间地面端收不到执行命令。等飞控确认落地并上锁，两车才能接到任务。还会对临时日志做两次反例测试，分别删除地面放行记录、制造空地任务重叠，检查核验程序是否拒绝。

```bash
.run/oath-env/bin/python practice/oath/tests/companion_bench.py --joint
```

加到完整回归里时使用 `bash robotnik.sh oath-test --bench --out practice/results/with-bench-01`。两种测试的摘要分别放在 `companion-bench.json` 和 `joint-bench.json`。这一步也不会尝试打开实际串口。见[成功和超时样本](PLATFORM_RESULTS.md#12-伴随计算机进程与虚拟串口)。

### 第一步，独立检查现场计划

本节被动检查只需 `bash robotnik.sh drone setup --host`。已有实验环境也可把以下 `drone monitor` 换作 `air-status`。

从 [专用空白模板](../practice/drone/plans/air-field.template.json) 复制到本地的 `.run` 下，例如 `.run/site-field.json`。模板中的 `null` 刻意无法通过验证。现场测绘后逐项填写，切勿复制仿真站坐标。

| 字段 | 需要确认的内容 |
|---|---|
| `home_wgs84`、`home_xy` | 同一停机点的 WGS84 纬度、经度和场地图中 x、y 米数 |
| `map_yaw_deg`、`height_m` | 经实测的坐标旋转，以及相对停机点的交接悬停与平飞高度 |
| `radius_m`、`ceiling_m`、`keepouts` | 最大范围、高度、禁入区中心与半径。检查整条往返航段，包括端点，预留 2 m 几何余量 |
| `sites` | 每个允许观察点的唯一 ID、设备名和地图坐标。当前仅支持一个停机点和一段直线往返 |
| `min_battery_pct`、`speed_m_s`、`dwell_s` | 最低交接电量、设定点移动速度与取图前悬停时间 |

```bash
bash robotnik.sh drone monitor --air-plan .run/site-field.json
```

这条命令只解析文件，输出计划摘要和目标点相对于停机点的 NED 坐标，便于与独立测量核对。检查通过仅表示格式、数值与几何关系满足代码约束。代码中的 2 m 余量没有考虑电压等级、电弧、旋翼、导线弧垂、导航误差或法规净距。

### 第二步，台架上被动读串口

先在安全的台架条件下完成检查，使用专用 MAVLink 串口、独立遥控链路和有经验的飞手。在 Linux 上核对串口设备名、读写权限、波特率和飞控的实际系统 ID。下例的设备路径为占位符。串口监测不发 MAVLink 心跳、设定点或配置命令。

```bash
bash robotnik.sh drone monitor --serial /dev/serial/by-id/YOUR_PX4 \
  --system 1 --baud 921600 --seconds 10 --air-plan .run/site-field.json
```

如需留存一份不含原始经纬度和设备路径的遥测摘要，给上面的串口命令加上 `--report .run/bench-01.json`。请使用已有目录中的新文件名。此时终端也只显示摘要。先看 `missing` 里有没有缺少的消息，再逐项检查 `exceeded_limit` 和 `max_silence_s`，最后检查 `complete_at_end`。后者只反映结束时的遥测状态，不能作为放飞依据。最长静默时间包含开头和结尾的等待。`updates_seen` 统计看到新数据的轮询次数，一次可能包含多帧。

[虚拟串口实测](results/serial-pty.json)中，暂停后恢复的例子最终退出码为 0，但本地位置曾中断约 0.68 秒，超出 0.45 秒的限制。发现这种情况应先解决链路或数据流问题，延长台架观察时间后复测。

也可以单独核对相机链路。以下命令用 ffmpeg 读取和验证一张 V4L2 图片，输出分辨率，退出时删除临时图像。它不打开飞控链路。设备名按台架实际情况选择。

```bash
bash robotnik.sh drone monitor --camera /dev/video0
```

不加 `--air-plan` 可单独读遥测。出现 `missing` 或 `stale` 时核对 [消息和新鲜度要求](../practice/drone/air/telemetry.py)。需要来自同一 PX4 主组件的 HEARTBEAT、LOCAL_POSITION_NED、GLOBAL_POSITION_INT、SYS_STATUS、EXTENDED_SYS_STATE、GPS_RAW_INT、ESTIMATOR_STATUS 和 HOME_POSITION。现场默认数据流未必包含这些消息。观察结束时链路完整和坐标稳定是两项检查，`handoff_blocker` 报告单帧不满足的条件，台架上未起飞是正常现象。退出监测后再让其他程序占用同一串口。

### 第三步，明确现场交接的界限

只看参数，单独检查飞行接口时用 `bash robotnik.sh drone handoff --help`。独立入口只执行飞手许可的一个观察点，没有地面互锁或任务回调。以下 `air-field` 入口面向另外配置的实验程序或联合 ROS 站。二者都要先验收现场条件，不可同时占用飞控。

```bash
bash robotnik.sh air-field --help
```

- **设备**　Linux、已配置的 PX4 多旋翼、持续可用的独立遥控链路、经标定的真实地图、开放区域定位、可用的 V4L2 下视相机与 `ffmpeg`。需单独验证图像方向、目标覆盖及时间延迟。
- **授权**　需显式指定 `--serial`、`--camera`、`--air-plan`、`--permit-site`。授权窗口 `--permit-seconds` 默认为 90 秒，只允许一次指定观察点的执行。无任务程序时独立入口生成这一项任务。提供 `--program` 时由程序提出该任务。授权到期不会自动续期。
- **交接**　现场链路不发送解锁指令。由飞手控制起飞并在实测停机点正上方达到指定高度，保持 PX4 Hold。程序检查位置、模式、速度、估计器、电量和状态持续性，只有满足条件并取得任务后才尝试转入 Offboard。之后会实际发送位置设定点并请求降落。`air-field` 是有控制能力的接口。
- **异常**　飞手改变模式、定位异常、数据过期或控制周期中断时，执行器会停止继续给出目标并交还控制。不会自动重新抢占。此时依赖飞手接管与机载保护，不能假设会自动安全返航。飞行执行进程断开后，独立入口立即提示飞手接管并给出诊断目录。先确认飞机实际状态，后看 `flight/error.log` 与遥测。失联不会被当成落地成功。受控取消在链路健康时尝试返回。飞行前须独立验证遥控接管、电子围栏、失联动作与返航净空。
- **联合 ROS**　需同时给出 `--socket`、`--map`、`--sites` 和正确的 `--station`。同机的 ROS 适配器通过私有 Unix 套接字传递状态。对应入口为 `ros2 launch oath_fleet_planner station.launch.py socket:=<路径> use_sim_time:=false`。地面端必须另行接入真实设备的导航、动作、传感器和坐标变换，报告匹配的站点配置摘要与真实时钟。平台只在两车都就绪、空闲、在线且距离停机点大于 3 m 时允许接入空中任务。飞手起飞前应先确认地面车辆已停稳、作业区已隔离。
- **现场数据**　`lab archive` 会复制任务输入、计划、程序、图像与证据。实际站点文件可能含真实坐标和设备信息。不要直接把现场归档、串口日志或 ULog 推到公开仓库。

### 联合接口下的互锁

下表仅适用于现场联合接口。仿真允许同时执行，见[共享选点](SHARED_GOALS.md)。

| 飞控与调度状态 | 平台动作 |
|---|---|
| 无新鲜遥测、飞手已解锁、正在等待交接，或空中任务仍未结束 | 阻止地面派单，也不释放已排队的车辆任务。分配器返回后再次读取飞行进程状态 |
| 车辆在执行中，飞控失联或状态不再允许地面运动 | 暂停调度，向正在执行的车辆请求取消，保留各任务令牌，等待各车单独确认 |
| 已恢复遥测且车辆已确认停止 | 出现过上述紧急暂停时，需要操作者确认现场、设备和控制权后手动恢复。不会因为重新连通而自动重派 |
| 飞行进程确认已落地、已上锁，空中任务已结束 | 调度未暂停时可向符合条件的车辆派单 |

查看状态中的 `field_interlock.ground_hold` 了解原因，`requires_resume` 表示需要人工恢复。查看 `events.jsonl` 中的 `ground_hold` 和 `field_stop` 核对经过。调度器的取消是软件请求，无法保证车辆已经物理制动，也管不到其他遥控器。机载保护、独立急停和人员隔离仍需另行验证。

### 建议的验收顺序

准备接触实物前，复制一份[分级验证记录模板](FIELD_CHECKLIST.md)。表内列出了被动串口报告、相机检查、车辆停车确认和飞控交接的复核项，并用一次中途断流说明如何判读结果。

1. 离线检查地图和计划。重放地面接力、中断、取消、算法超时的测试。
2. 在独立 SIH 与共用 Gazebo 中验证控制权交接、遥测丢失、错误计划和证据损坏。
3. 由硬件负责人完成台架与硬件在环试验，逐条记录实际固件、消息频率、相机、故障响应和接管结果。
4. 获得批准后在隔离测试场进行单机受控试验。再以静止地面车验证协作，最后评估多设备联动与现场条件。

未完成后两项之前，本仓库提供的是可移植的接入代码和仿真证据。现场作业资格、飞行空域与变电站安全评审需要独立确认。
