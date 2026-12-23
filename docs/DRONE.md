# 在变电站里飞第一趟 X500

这一页只用无人机模块。变电站是环境，RB-Watcher 和 X500 是设备，你写的 Python 程序决定检查哪个观察点。PX4 负责飞行。可以先让两台车停在起点，等无人机接口跑通后再研究怎样协同。

直接看[两次飞行的俯拍图和轨迹](results/drone-station/)。如果只想验证已有结果，准备 `--host` 环境后，在仓库根目录执行 `bash robotnik.sh drone check docs/results/drone-station --expect N08 N01`。

不需要安装 OATH、求解器或取送货的作者代码。当前支持一架多旋翼、具名观察点、单点往返和落地后再次派飞。地面车继续使用原来的控制台。要做动态分配时，再用[实验模块](EXPERIMENT_GUIDE.md)。

## 先看流程

```mermaid
flowchart LR
  A["加载场景和两台车"] --> B["X500 上电并等待 PX4 自检"]
  B --> C["查看可用点位和状态"]
  C --> D["命令行或 Python 选点"]
  D --> E["起飞、悬停和取图"]
  E --> F["返航、落地、上锁"]
  F --> G["检查照片与飞行回执"]
  G --> C
```

第 1 步只需准备一次。第 2 步保持运行。第 3 至 6 步在第二个终端完成。每次都从仓库根目录开始。

## 1. 准备运行环境

推荐 Ubuntu 24.04 x86-64、Python 3.12、Git、`python3-venv`、Podman 或 Docker。当前账号需要能正常使用容器引擎。若两者都有，启动器优先使用 Podman。第一次需要联网获取工作坊、ROS 2 Jazzy、Gazebo Harmonic、PX4 v1.16.2 及其模型。请预留编译和[容器副本的磁盘空间](../containers/)。

```bash
bash robotnik.sh drone setup
```

准备结果包括独立的 `.run/drone-env`、工作坊镜像和 `.run/px4-gazebo`。已通过版本与文件检查的仿真包可以复用。如果只想核查已存档照片、运行单元测试或使用只读现场检查，改用 `bash robotnik.sh drone setup --host`，它不会构建场景。

查看可用点位不会启动飞机。

```bash
bash robotnik.sh drone sites
```

| 点位 | `robot_map` 中的 X、Y，单位 m | 高度 | 说明 |
|---|---|---|---|
| 停机点 | −3.00，1.00 | 地面 | 起飞和降落位置 |
| N08 | −4.71，−3.00 | 11 m | 从第一侧俯视站内设备 |
| N01 | 1.00，−1.00 | 11 m | 从另一侧观察同一设备 |

点位来自 [Gazebo 计划](../practice/drone/plans/air-gazebo.json)。地面任务名 `G08` 与飞行观察点 `N08` 是两种编号。本页直接给飞机发 `N08`。

## 2. 终端 A 启动场景，保持这个终端打开

如果你使用有显示器和 X11 凭据的 Ubuntu 桌面，可以这样运行。

```bash
bash robotnik.sh drone start --gui --name station-01
```

在无显示器的服务器上，改用下面这一条。本次验收使用这条路径。

```bash
bash robotnik.sh drone start --name station-01
```

二选一。指定的名称需要是新目录名，省略 `--name` 会自动生成。启动器等待 Gazebo 时钟和模型位姿，再启动 PX4 软件在环与本地服务。看到“服务已启动”后打开第二个终端。首次编译和容器启动需要时间。

如果已经手动用 `bash robotnik.sh start fleet px4:=true` 开了场景，可以在相同工作区执行 `bash robotnik.sh drone start --attach`。不要对已有飞行任务或别人的批跑使用此命令。普通 `fleet` 启动后不能再动态补挂 PX4 模型。退出附加模式时，原场景继续运行。

## 3. 终端 B 检查飞机

```bash
bash robotnik.sh drone status
```

```bash
bash robotnik.sh drone ready
```

`status` 立即查询。`ready` 等到 PX4 自检、定位、停机位置和下视相机满足条件。若仍在等待，先查看终端 A 和 `drone status` 中的原因。需要机器可读数据时，给 `sites`、`status` 或 `ready` 加 `--json`。

## 4. 选择一种发任务的方法

### 用命令行发一趟

```bash
bash robotnik.sh drone fly N08
```

它会打印任务编号和飞行阶段。看到 `succeeded` 时，程序已核验目标点、取图与落地上锁。任务期间仍可从其他终端查询状态。需要提前拿到任务编号时使用 `--no-wait`，再用 `drone result 任务编号` 查询。查询返回 `null` 表示还在进行。

### 用自己的 Python 发一趟

如果刚飞完 N08，等飞控重新就绪再发 N01。这里是一个可以单独运行的[示例程序](../practice/drone/examples/inspect_station.py)。

```bash
python3 -m practice.drone.examples.inspect_station N01
```

调用方只需 Python 标准库。复制示例后，先改 `choose_site`，让它根据设备状态、传感器分析结果或自己的算法返回一个点位名。最小写法如下。

```python
from practice.drone import Drone

drone = Drone()
state = drone.wait_ready()
print(state["sites"])
receipt = drone.visit("N08")
if receipt["outcome"] == "succeeded":
    print("回执", receipt["evidence"])
    print("照片", receipt.get("frame"))
```

`visit` 会等待任务完成。要让地面程序同时处理其他事件，改用 `token = drone.submit("N08")`，随后查询 `drone.result(token)` 或 `drone.wait(token)`。图片和回执路径相对 `practice/results/<本轮目录>/`。一次只能有一个飞行任务。接口使用本机私有 Unix 套接字，只对仿真开放。程序退出或等待超时不会自动重复派飞。

### 中途取消

只按当前任务编号请求取消。用 `status` 找到编号，替换以下占位文字。

```bash
bash robotnik.sh drone cancel 任务编号
bash robotnik.sh drone result 任务编号
```

取消是请求。收到终态、确认位置与上锁前不要继续发任务。取消或故障后，当前会话可能锁定。先保留日志并确认状态，再重新开始。本地取消和停止命令不控制实体飞机。

## 5. 验证这次拿到了什么

如果按上面先飞 N08、再飞 N01，按实际顺序验收。只飞过一个点就只写那个点。省略 `--expect` 会检查已记录的全部任务。

```bash
bash robotnik.sh drone check practice/results/station-01 --expect N08 N01
```

| 问题 | 在这轮目录中看哪里 |
|---|---|
| 运行的代码、镜像和点位计划 | `session.json`、`flight-plan.json`、`flight/simulator.json` |
| 何时接单、取消或返回结果 | `events.jsonl` 按发生顺序保存对应任务编号 |
| 飞行高度、电量、模式与位置 | `flight/telemetry.jsonl`，仿真时钟与主机时钟分别记录 |
| 这一趟的证据 | `flight/<任务编号>/observation.json` 和 Gazebo 下的 `frame.png` |
| PX4 启动、告警和 ULog | `flight/gazebo/` 或 `flight/sih/` |

检查会重算图像摘要并核对计划、证据、取图时机、位置与着陆。它只能说明这次任务得到了符合检查规则的记录。实际设备的缺陷、画面覆盖、算法准确率需另行评估。

## 6. 关闭和归档

```bash
bash robotnik.sh drone stop
```

服务空闲时才能正常停止。由它启动的场景随之关闭。手动启动的场景仍由原来的终端管理。成功仿真可以复制为小型证据包，原目录保留完整飞控日志。

```bash
bash robotnik.sh drone archive practice/results/station-01 --out practice/results/station-01-proof --track
```

`--track` 适用于有完整原始遥测的 Gazebo 会话。打开归档中的 [track.svg](results/drone-station/track.svg) 看俯视轨迹、高度和拍照时刻，用 [track.csv](results/drone-station/track.csv) 对比每一时刻的位置估计与仿真真值。若缺少原始遥测，去掉这个选项即可仅导出回执和照片。现场资料必须由现场本地管理。

## 7. 把选点逻辑换成自己的算法

先把输入写清楚。程序可以读取 `state["sites"]` 中的设备、点位、航高和预计往返时间，也能读上一趟相机保存的文件。输出暂时限制为一个点位名。先决定**去哪里**，收到带编号的回执后再决定**下一步做什么**。位置控制、模式切换和飞行时序由执行器维护。

例如先按目前位置选较近的点，成功后再访问另一个点。这个小实验可以反复跑，不用为每一轮再写一套 Bash。先启动仿真，把下面的代码放在仓库根目录的个人 Python 文件中运行。

```python
from math import dist
from practice.drone import Drone

uav = Drone()
remaining = {"N08", "N01"}
while remaining:
    state = uav.wait_ready()
    sites = state["sites"]
    goal = min(remaining, key=lambda name: (dist(state["xy"], sites[name]["xy"]), name))
    result = uav.visit(goal)
    print(goal, result["outcome"], result.get("frame"))
    if result["outcome"] != "succeeded":
        break
    remaining.remove(goal)
```

每个观察点都从停机点出发并返回。这个例子只改变执行顺序。需要地面照片触发复核时，可把上面的选点判断放入 [任务程序的 decide](ALGORITHM_GUIDE.md)，再用分配器处理车和飞机的可用性。已有三个对照组、单步和[批量实验入口](EXPERIMENT_GUIDE.md)继续保留。运行调度实验前先停止独立无人机服务，避免两个程序争用同一架飞机。

## 8. 给视觉和协同程序接入 ROS 2

X500 配置了[两台固定相机](../practice/drone/gazebo/x500_cameras.sdf)。下视 RGB 相机在机身中心下方 14 cm，负责保存巡检照片。前向深度相机位于机身前方 13 cm、下方 6.5 cm，沿机头方向观测，水平视场约 87°。两路各为 5 Hz，视野不同，不能直接用深度图的同一像素给下视照片测距。深度数据只供订阅，飞控没有启用自动避障。

已有同版本 PX4 包可以复用。更新代码后重新启动场景，使用 `bash robotnik.sh drone start --gui` 可在 RViz 查看 **X500 down camera** 和 **X500 forward depth**。安装位置和实测读数见[双相机挂载检查](results/x500-cameras/)。

在 `drone start` 的同场仿真中，下面的话题都在 `rb-fleet` 容器内。传感器使用 ROS 2 的 `qos_profile_sensor_data` 订阅。图像时间戳来自 Gazebo 仿真时钟。不要拿主机当前时间去查图像对应的位姿。

| 话题 | 消息类型 | 用途 |
|---|---|---|
| `/uav_1/camera/image_raw` | `sensor_msgs/Image` | X500 下视图像，640 × 480，RGB8 |
| `/uav_1/camera/camera_info` | `sensor_msgs/CameraInfo` | 相机矩阵、畸变、校正和投影参数 |
| `/uav_1/depth/image_raw` | `sensor_msgs/Image` | 前向深度，640 × 480，32FC1，单位米，裁剪范围 0.2–20 m，过滤非有限值 |
| `/uav_1/depth/camera_info` | `sensor_msgs/CameraInfo` | 前向深度相机的独立内参 |
| `/uav_1/ground_truth/pose` | `geometry_msgs/PoseStamped` | 以 `robot_map` 为参考的模型真值，供评价 |
| `/robot/robotnik_base_control/odom` | `nav_msgs/Odometry` | 一号车里程计 |
| `/robot_2/robotnik_base_control/odom` | `nav_msgs/Odometry` | 二号车里程计 |

两台相机的光学坐标轴均为 X 向右、Y 向下、Z 朝镜头前方。按图像时间查 TF，从 `robot_map` 经 `uav_1/ground_truth/model` 到 `uav_1/ground_truth/base_link`，再分别连接下视的 `uav_1/camera_link → uav_1/camera_optical` 和前向的 `uav_1/depth_camera_link → uav_1/depth_camera_optical`。模型原点在机身下方 24 cm，`ground_truth/pose` 保留模型原点口径。这条链使用仿真真值。比较定位算法时，把真值留给评估，飞控依据 PX4 估计执行。单张图像和相机参数只能确定视线。要把像素投影到具体位置，还需要深度、已知平面或设备几何。两车的里程计原点也不相同，合并轨迹前应分别变换到地图。

在终端 C 进入已经启动的场景。

```bash
bash robotnik.sh shell fleet
```

下面三行在容器内运行。它们订阅传感器，不会调用飞行控制。

```bash
source /opt/ros/jazzy/setup.bash
source /practice/fleet_ws/install/setup.bash
python3 -B /practice/drone/tests/ros_probe.py
```

检查 `received` 中七个话题的样本数。`synchronized` 和 `depth_synchronized` 分别给出下视、前向图像与各自内参和 TF 的匹配结果。前向画面中心的深度为 `center_m`，超出量程时为 `null`。只检查无人机可追加 `--uav-only`。用 `exit` 离开容器内的终端。仿真仍在运行。想换自己的订阅器，可以从[这个只读示例](../practice/drone/tests/ros_probe.py)开始。

**下一步小实验**　打开[把俯拍图中的两台小车放回地图](results/drone-camera/)。先目测一台车的像素位置，运行示例检查图像时间和内容，再用相机内参、对应时刻的 TF 和已知地平面估计地图坐标。这个例子只读归档，可在没有 ROS 的电脑上做。

## 9. 电脑资源有限时只测飞控

只想测试代码能否等待就绪、提交任务和收回执，可以在 Linux 上使用 PX4 内置的 SIH 四旋翼软件在环。需要基本的 C/C++ 编译工具、make、网络和 Git 子模块访问。首次准备会获取固定版本的 PX4 并建立独立的构建环境。

准备一次。

```bash
bash robotnik.sh drone setup --sitl
```

终端 A 启动飞控。

```bash
bash robotnik.sh drone start --backend sitl --name sih-01
```

终端 B 检查并飞一趟，步骤同上。

```bash
bash robotnik.sh drone ready
bash robotnik.sh drone fly N01
bash robotnik.sh drone check practice/results/sih-01 --expect N01
bash robotnik.sh drone stop
```

该模式使用 [4 m 的 SIH 计划](../practice/drone/plans/air-sitl.json)，只有 PX4 遥测。[这份示例回执](results/drone-sih/)没有照片，做视觉实验请用 Gazebo。估计器或模拟传感器异常时保留失败记录。[以前的失败样本和排查说明](PLATFORM_RESULTS.md)也保留在仓库里。

## 10. 从软件检查走向实物

在没有运行高负荷仿真的 Linux 主机上，先用独立测试验证接口。第二条包含第一条的所有检查，额外运行一次虚拟串口测试，按需要二选一。

```bash
bash robotnik.sh drone test
bash robotnik.sh drone test --bench
```

虚拟串口测试在本机创建临时伪终端，以合成的 MAVLink 消息模拟飞手已经悬停。测试相机产生一张纯色图片，模拟位置按设定点直接跟踪。它检查模式切换、位置设定、降落和回执，不碰实体硬件。**通过它不能证明真实飞控、遥控接管或相机已经可用。**

实机侧的代码运行于 Linux 伴随计算机，PX4 保持原有飞行控制功能。当前依赖专用 MAVLink 串口、下视 V4L2 相机和 `ffmpeg`。先按[分级记录表](FIELD_CHECKLIST.md)和 [PX4 指南](PX4.md#第一步独立检查现场计划)完成现场测绘、无桨台架、硬件在环、保护和独立接管验证。现场文件放在本地，勿上传真实坐标或图像。

| 入口 | 能力和边界 |
|---|---|
| `drone monitor` | 只解析现场计划、被动监听串口或试采相机。不发 MAVLink 命令、心跳或设定点 |
| `drone handoff` | 有控制能力。接受一次明确指定的观察点。需飞手先起飞并在实测交接位置保持 Hold，检查通过后才尝试进入 Offboard。不会自动解锁，执行期间会发送设定点并请求降落 |
| `air-field` | 可选的联合实验入口，需另外准备[实验环境](PX4.md#4-如何把研究程序接到伴随计算机)、算法和真实地面站。[车机互锁](PX4.md#联合接口下的互锁)只在联合接口启用 |

只查看参数说明不会连接设备。

```bash
bash robotnik.sh drone monitor --help
bash robotnik.sh drone handoff --help
```

独立 `handoff` 不管理地面车辆，飞手和地面负责人需先确保车辆停驻、空域和起降区域隔离。失联或飞手切换模式后，执行器让出控制，不会再次抢占。不要依赖终端取消来处置实体飞机的异常。当前实现没有在线避障、导线识别或自动净空评估。尚未进行实物台架、硬件在环或实飞验收，不能直接用于带电站作业。
