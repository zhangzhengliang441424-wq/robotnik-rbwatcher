# 从一项任务学会做对照实验

先选一个具体问题。例如，二号车临时下线时，OATH 和路网最近邻，谁能更快完成整批巡检？先不要改地图、调车速或换飞控。把其他条件固定，最后只换分配器。

在 Ubuntu 24.04 的项目根目录执行。每个代码框都可以单独运行。指定的输出目录必须是新目录，重复练习时换一个名字，或省略 `--out` 让平台生成日期和编号。

## 0. 准备一次

```bash
bash robotnik.sh setup
```

这一步创建 `.run/oath-env`，下载并核验固定版本的作者代码和工作坊地图，生成对齐到 `robot_map` 的占据栅格。需要 Git、Python 3.12、`python3-venv` 和联网。下面的离线练习不启动容器。

如果只想先看实验长什么样，可以直接读 [已归档的仿真实验](results/gazebo-review/README.md)，或在这里逐步回放。

```bash
bash robotnik.sh lab trace docs/results/gazebo-review --step
```

## 1. 固定场景，找出谁能做什么

```bash
bash robotnik.sh lab list
```

```bash
bash robotnik.sh lab inspect air-ground
```

打开 [air-ground.yaml](../practice/experiments/air-ground.yaml)，顺着文件里的路径读。YAML 里的相对路径从该 YAML 所在目录计算，终端参数从你的当前目录计算。

| 先读哪一项 | 它回答什么问题 |
|---|---|
| [scene](../practice/experiments/scenes/substation.yaml) | 哪张地图、哪套车队、哪份飞行计划？ |
| [fleet](../practice/fleet_ws/src/station_fleet/config/station.yaml) | 一号车能拍照。二号车能拍照和激光扫描。两车初始位置、速度和能力写在这里。 |
| [tasks](../practice/oath/fixtures/station-eight.csv) | 开局有八项地面任务。每行是编号、类型和地图坐标，单位为米。 |
| `events` | 从启动实验算起，在第几秒加任务、改优先级、让谁下线或恢复？ |
| `max_batch` | 每轮分配给一台车的任务数上限。无人机一次只接一个往返任务。 |
| `tick_s` 和 `horizon_s` | 离线模型每步前进多少秒，以及允许实验运行多久。 |

无人机的观测点写在场景引用的飞行计划里。算法只引用 `N08` 等点位名。独立模型和共用 Gazebo 场景采用不同的仿真高度，见 [PX4 说明](PX4.md)。

## 2. 预览第一轮，不移动设备

```bash
bash robotnik.sh lab plan air-ground --mode oath --out practice/results/first-round
```

先读代价表。每行是一个任务，每列是一台设备，数值表示估计秒数，横线表示不具备能力或不可达。无人机代价包含起降、观察和返航。种子 42、每轮上限 1 时，可把下列数字和终端核对。

| 首轮设备 | 分到的任务 | 模型估时 | 怎样理解 |
|---|---|---:|---|
| 一号车 `robot` | P04 | 10.94 秒 | P08 单点估时更短。OATH 先考虑任务分组和竞价，所以当前分配可以与最近邻不同。 |
| 二号车 `robot_2` | P06 | 8.16 秒 | P06 要求激光扫描，一号车对应的格子是横线。 |
| 无人机 `uav_1` | A08 | 17.25 秒 | 时间表在第 0 秒加入 A08，只有空中执行器能接。 |

打开 `practice/results/first-round/decision.json`，先看 `input.costs` 和 `input.eligible_tasks`，再看 `output.bids` 和 `output.batches`。竞价的分数是选任务用的量，不能当成实际耗时。最近邻和自写算法可以没有竞价记录。

## 3. 每次只往前走一个事件

```bash
bash robotnik.sh lab run air-ground --mode oath --step --out practice/results/first-oath
```

每次停下来先猜下一步，再按回车。输入 `c` 连续执行，`q` 停止并保留部分记录。单步只用于离线模型。

| 相对时间 | 会发生什么 |
|---:|---|
| 0 秒 | 三台设备同时接单。 |
| 2 秒 | 二号车下线，平台请求取消 P06。此时还不能把同一项任务发给另一台设备。 |
| 2.5 秒 | 在 0.5 秒一步的模型里，收到取消回执后 P06 才回到待派状态。 |
| 4 秒 | 插入高优先级拍照任务 D01。 |
| 8 秒 | 二号车上线，这次 OATH 分配给它 D01。P06 仍然存在。 |
| 10 秒 | 追加空中任务 A01。等 A08 结束且无人机重新就绪后才能接。 |

这个过程一直重复，直到任务完成或触发停止条件。Gazebo 中返回结果需要真实的仿真传感器反馈，具体时刻会不同。

## 4. 先查证据，再看指标

```bash
bash robotnik.sh lab check practice/results/first-oath
```

应看到 11 项任务完成。执行次数可以超过 11，原因是中断后的重新派发。核验会检查设备能力、重复执行、令牌、前置任务、回执和证据。离线模型生成明确标记的模拟回执。共用 Gazebo 才会生成无人机下视图和地面传感器文件。

```bash
bash robotnik.sh lab trace practice/results/first-oath --step
```

### 想知道这一秒车和飞机在哪里

不想重新跑仿真，可以下载 [空地接力地图](results/review-replay.html) 或 [动态重派地图](results/dynamic-replay.html)，用本地浏览器打开。首次显示第一张航拍的时刻。点“回到开局”，再按“下个事件”或拖动滑块。当前的“已发布”只数已经进入系统的任务。

在动态样例中依次选择 2.00、8.00、19.20、57.60 和 64.20 秒。留意二号车下线期间 P06 的状态、上线后先接了什么，以及两次空中取图时其他车正在哪里。

重跑个人实验时，把**原始目录**转成可离线打开的单个网页。以下示例使用上一步的离线结果，换成同场 Gazebo 的原始目录就能看到无人机高度和飞行轨迹。

```bash
bash robotnik.sh lab trace practice/results/first-oath --html practice/results/first-oath.html
```

- 蓝色、橙色分别是两辆车，紫色虚线是 X500 在地面上的投影。独立飞控和离线模型没有同场真值，仅呈现地面轨迹。直线仅连接相邻采样点，地图无法说明整个三维航段都无障碍。
- 使用原始 `trajectory.csv`、`events.jsonl` 以及同场的 `flight/telemetry.jsonl`。只在地图内容摘要相符时画占据区。超过 1.2 秒没有新位置就隐藏该设备的位置点。地图导出会检查任务和证据，原始轨迹本身没有独立签名。
- 这两份示例用的是 [同一张底图的转换规则与来源](results/sitl-program/README.md)。便携归档通常省略大体积的原始轨迹，仍然可以文字回放。需要交互地图时先在原始目录上导出 HTML，再一起保存。现场模式不提供这种导出。

### 保存实验

可将已核验的实验与采样文件复制到一个新目录，方便保存到移动硬盘或交叉复核。

```bash
bash robotnik.sh lab archive practice/results/first-oath --out practice/results/portable-oath
```

| 想查什么 | 从结果目录打开 |
|---|---|
| 用了哪个版本、种子、输入、算法 | `run.json` 和各输入快照 |
| 这一轮仿真实际用了哪个镜像 | 新版 Gazebo 运行的 `run.json` 中，查看 `software.fleet_image_sha256` |
| 为什么派给它、哪个任务被中断 | `events.jsonl`，一行一个事件 |
| 当前任务、轨迹、进度 | `status.json`、`trajectory.csv` |
| 自定义算法读到了什么 | `allocations.jsonl`，仅外部分配器的原始运行目录 |
| 任务对应哪个文件 | `checked-tasks.csv` 和 `audit.json` |
| 飞行过程和着陆证据 | 原始目录的 `flight/telemetry.jsonl`，以及每次任务的 `observation.json` |

归档保留核验所需的快照、事件、证据和文件摘要。完整遥测、轨迹、求解器输出、ROS 日志和 ULog 留在原始目录。新版本清单还会核对输入文件和证据的 SHA-256。校验能发现误改，不能代替签名或第三方见证。

## 5. 只换算法

保持场景、程序和种子相同，改用路网最近邻。

```bash
bash robotnik.sh lab run air-ground --mode dijkstra_nearest --out practice/results/first-road
```

```bash
bash robotnik.sh lab compare practice/results/first-oath practice/results/first-road
```

在打印的目录里打开 `report.html`，点击算法名展开时间线。先核对完成数、中断和失败，再看场景用时与地面总行程。示例中 OATH 用时 86 秒，地面合计 53.37 米。路网最近邻用时 99.5 秒，地面合计 45.45 米。选择最短完工时间和选择最短地面行程，会得到不同答案。单个种子无法说明普遍优劣。

如果两次 Gazebo 用的标签都叫 `jazzy-cyclone`，但期间重新构建过镜像，先检查 `software.fleet_image_sha256`。这里记录的是运行中容器使用的完整镜像 ID。不同 ID 可能来自依赖、构建时间或工作坊代码变化。为了保证对照条件相同，`lab compare` 会拒绝混比两个不同的 ID，也会拒绝把缺少 ID 的旧记录与有 ID 的新记录混在一起。旧归档仍可单独核验。批跑在 `summary.csv` 保留各轮结果，仅按相同条件统计配对样本。

## 6. 熟悉后，一条命令批量比较

保留原三个算法标识和各自的单独入口。

```bash
bash robotnik.sh lab run ground --mode euclid_nearest
bash robotnik.sh lab run ground --mode dijkstra_nearest
bash robotnik.sh lab run ground --mode oath
```

不指定 `--modes`，默认就是这三组。下面是 2 个场景 × 3 个算法 × 2 个种子，共 12 轮。

```bash
bash robotnik.sh lab batch ground air-ground --seeds 42 43
```

如果经常重复同一组实验，可以把组合存在 [three.yaml](../practice/experiments/batches/three.yaml) 中。这个文件只选择场景、内置算法、执行环境和种子。里面的场景文件路径从批次 YAML 所在目录算起。先看本次会跑几轮，不启动仿真，也不执行算法。

```bash
bash robotnik.sh lab batch --config practice/experiments/batches/three.yaml --dry-run
```

去掉 `--dry-run` 就会执行与上面相同的 12 轮。若只想先试两轮，命令行参数会覆盖配置文件中的对应项。

```bash
bash robotnik.sh lab batch --config practice/experiments/batches/three.yaml --seeds 42 --modes oath
```

`--config` 和直接指定场景列表二选一。可以在两种写法后面都加上 `--dry-run`、`--backend` 或 `--max-batch`。外部 Python 代码要用 `--allocator` 或 `--program` 明确选择。预览会读取程序、检查入口并计算摘要，不会导入程序、执行任务或创建结果目录。场景内的点位、详细成本与首轮可行性另用 `inspect` 和 `plan` 核对。

想复现 [结果表](PLATFORM_RESULTS.md)，再加上稀缺能力保护和一个独立匹配算法。

```bash
bash robotnik.sh lab batch ground air-ground \
  --modes euclid_nearest dijkstra_nearest oath oath_scarcity \
  --allocator practice/algorithms/matching.py --seeds 42 43
```

`batch.json` 保存本次组合、每轮派单上限和算法标识。每轮结束更新 `summary.csv` 与 `summary.json`。失败记录写明原因，整个批次返回非零退出码。最后生成 `report.html`。有可配对的实验时，`by-method.csv` 给出相同条件下各方法的均值、样本标准差、实际配对种子和请求的种子数。某个方法在一个种子上失败，该种子的其他方法也不进入配对均值。只有一个样本时标准差留空。

无需先跑完全部实验。下载 [可直接打开的样例报告](results/model-report.html)（GitHub 文件页右上角的下载按钮）或在克隆的仓库中双击 `docs/results/model-report.html`。页面不需要联网。

打开 `report.html`，先看每个场景有几组种子成功配对。例如下面左表中 OATH 地面用时的 103.00 秒是两次实验的均值，13.44 秒是样本标准差。点下方的种子编号跳到那一轮，再点方法名称展开时间线，检查时间花在等待、移动还是重派上。各方法即使都完成了任务，若程序实际生成的任务不同，也不能放进同一组配对统计。

![两个场景、五种算法的配对结果，表下方的种子编号在本地 HTML 中可以点击](results/overview.png)

**区分三个参数。** `batch` 决定跑几轮实验，`--max-batch 2` 决定一轮派单时每台车最多接几项，`--seeds 42 43` 改变路网采样。重复相同种子并不会产生独立的离线样本。

如果打算研究对路网采样的敏感性，可以参考 [20 组种子配置](../practice/experiments/batches/roadmap-seeds.yaml) 和 [160 轮结果](PLATFORM_RESULTS.md)。保留场景和任务不变，先按种子配对再计算时间差与距离差。

### 只改一个条件，二号车掉线会怎样

研究“掉线造成的影响”时，先把地图、设备、任务和发布时间固定。`always-online` 与 `air-ground` 只差二号车的离线与恢复事件。先挑两个用时变化方向相反的种子，看将要运行的 12 轮。

```bash
bash robotnik.sh lab batch --config practice/experiments/batches/outage.yaml --seeds 120 124 --dry-run
```

去掉 `--dry-run` 运行这 12 轮。再去掉 `--seeds 120 124` 就会按文件中的 20 个种子跑 120 轮。先在相同条件下比较算法，再固定算法看同一个种子前后差多少。[打开完整对照实验](results/outage/)，按步骤追踪 P06、P02 最后由谁完成。

### 单独验证小车的定位

先按 [Gazebo 准备步骤](PX4.md) 安装仿真。想知道结果受定位误差影响多大，先用相同的场景、种子和算法运行两轮。第一轮小车直接用仿真位置，第二轮让 AMCL 根据激光、地图和里程计估计位置。两轮都能看见真值作为评估依据，第二轮不会把它交给导航。

```bash
bash robotnik.sh lab run ground --backend gazebo --localization truth --arrival position --seed 42 --out practice/results/ground-truth-01
bash robotnik.sh lab run ground --backend gazebo --localization amcl --arrival position --seed 42 --out practice/results/ground-amcl-01
```

两次都用 `--arrival position` 固定了地面到点规则。这里有两个独立的选择。

| 选项 | 想回答的问题 | 可以怎样选 |
|---|---|---|
| `--localization` | 车根据什么判断自己在哪儿？ | `truth` 用仿真位置，`amcl` 用传感器估计 |
| `--arrival` | 车靠多近才算到，需不需要摆正车头？ | `position` 只看平面距离，容差 0.30 米。选 `pose` 则要求 0.20 米以内，且朝向误差不超过 0.18 弧度，约 10° |

Nav2 用导航估计的位置判断是否到达。哪怕任务显示成功，车的实际位置也可能偏得更远。检查设备朝向时还要考虑相机安装角和取景范围。

打开每轮的 `localization.json`。先看 `aligned_samples` 有多少时间对齐的记录，再看 `p95_error_m`。例如 0.30 表示约 95% 的对齐样本误差不超过 30 厘米。再打开 `attempt_positions.csv`，看每项地面任务结束时实际离目标还有多远。空白表示没有足够接近的观测，不要填成零。无人机的三维误差在 `audit.json` 的 `flights` 中单独记录。

只在固定定位方式内排名。例如想比较三种算法在 AMCL 下的表现，先预览，再去掉 `--dry-run` 执行。

```bash
bash robotnik.sh lab batch ground --backend gazebo --localization amcl --seeds 42 --dry-run
```

批次 YAML 支持 `backend: gazebo`、`localization: amcl` 和 `arrival: position`。在 `lab` 里，Gazebo 默认为 `truth` 和 `position`。离线模型和独立飞控不运行地面导航，不能使用 `--localization` 或 `--arrival`。

### 用同一个目标指挥车和无人机

先运行 `bash robotnik.sh lab inspect paired`。场景会列出可选的地面任务和对应空中观察点。用 `bash robotnik.sh lab plan paired --target L01` 验证选择，随后把 `plan` 换成 `run`。按编号选择、鼠标点选与批跑的完整操作见 [共享目标指南](SHARED_GOALS.md)。

## 7. 创建自己的实验

复制 [air-ground.yaml](../practice/experiments/air-ground.yaml) 到同目录，例如 `my-shift.yaml`。把 `name` 改成 `my-shift`，把二号车的恢复时间从 8 改成 9 秒，保持事件按时间升序，其余参数不变。

```bash
bash robotnik.sh lab inspect my-shift
bash robotnik.sh lab plan my-shift --mode oath
bash robotnik.sh lab batch air-ground my-shift --modes dijkstra_nearest oath --seeds 42 43
```

这里改变的是任务时间表，报告会分场景展示。要让加单取决于照片或任务是否完成，使用 [任务程序](ALGORITHM_GUIDE.md)。要让算法自己选择由谁完成任务，使用分配器。

## 原来的命令还在哪里

- 原双车交互入口已更名为 `bash robotnik.sh sim --mode oath --max-batch 1`（旧别名 `oath` 仍兼容）。另开终端用 `bash robotnik.sh sim-ctl start`（旧别名 `oathctl` 仍兼容）。替换 `--mode` 即可分别运行两个最近邻。先确认车辆和导航就绪。
- 原三模式 Gazebo 动态批跑会冷启动车队并在每轮结束时关闭。先结束已有实验，再执行以下命令。它使用原 [事件 JSON](../practice/oath/fixtures/dynamic-events.json)，含真实的仿真障碍物和代价地图检查。与本指南十秒内的空地时间表是两组实验。
- 原 12 点离线对照、稀缺能力消融、AMCL 和跨障场景说明见 [OATH 入口](../practice/oath/README.md)。`test`（旧别名 `oath-test`）会准备八点与十二点的对齐夹具。

```bash
.run/oath-env/bin/python practice/oath/run_gazebo_dynamic.py --headless \
  --timeout 1200 --out practice/results/original-three
```

只跑一种时加 `--mode oath`，只跑静态时加 `--static`。空地批跑如何切换 PX4 后端见 [飞行指南](PX4.md)。
