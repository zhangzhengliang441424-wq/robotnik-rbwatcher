# 如何把自己的算法接进来

以“地面照片触发空中复核”为例。任务程序决定是否要复核，分配器决定谁先去哪里，执行器负责飞行、导航和采样。三个环节可以分别替换。

| 论文关注的问题 | 最先改的文件 | 一般不用动 |
|---|---|---|
| 固定时刻到达的新任务、任务量或可用车辆 | [实验 YAML](../practice/experiments/air-ground.yaml) 和 [点位表](../practice/oath/fixtures/station-eight.csv) | 分配算法和飞控 |
| 如何用传感器结果决定是否补检 | [任务程序](../practice/oath/programs/ground_air_review.py) 的 `decide` | 车辆导航 |
| 拍卖、匹配、拍卖权重、多车任务排序 | [独立分配器](../practice/algorithms/matching.py) 的 `allocate` | ROS 通信和飞控 |
| 地图预处理、路网采样（Halton / PRM / 栅格最短路） | [halton_oath.py](../practice/estimators/halton_oath.py) 或 [demo_clearance_astar.py](../practice/estimators/demo_clearance_astar.py) 的 `estimate`（默认 `--estimator euclidean`，内置 `grid`） | 执行真值与飞控 |
| 代价地图、空中航程模型 | [routing.py](../practice/oath/routing.py) | 任务回执与批跑入口 |
| 新的飞行控制、连续轨迹、在线视觉伺服 | 单独开发执行器，先在模拟器验证 | 不能仅靠这两个决策函数完成 |

## 练习一，替换分配器

直接打开 [first_fit.py](../practice/algorithms/first_fit.py)。它按设备编号依次选择尚未分配的第一个可行任务，教学用，故意不优化距离或优先级。先猜它跟 OATH 有什么不同。

```bash
bash robotnik.sh lab plan air-ground --allocator practice/algorithms/first_fit.py
```

同一场景与种子 42 下，平台默认使用 `--estimator euclidean`（零预处理欧氏距离），也可以加 `--estimator grid`（确定性栅格最短路）、`--estimator practice/estimators/demo_clearance_astar.py`（无 Halton 采样的安全距离加权 8 连通粗栅格 A* 示例）或 `--estimator halton_oath`（OATH 自适应 Halton 路网）进行正交消融对比。打开各自的 `decision.json` 对照输入和输出。

```bash
bash robotnik.sh lab run air-ground --allocator practice/algorithms/first_fit.py --step
```

新论文的入口是普通 Python 函数 `allocate(snapshot)`。它收到的都是可序列化数据。此处的字典只包含部分字段。

```python
def allocate(snapshot):
    remaining = list(snapshot["eligible_tasks"])
    routes = {}
    for name, costs in sorted(snapshot["costs"].items()):
        # 只在有资格且未被其他设备选中的任务中找最短预计时间。
        first = costs["first_s"]
        allowed = [task for task in remaining if first[task] is not None]
        if allowed:
            task = min(allowed, key=lambda key: (first[key], key))
            routes[name] = [task]
            remaining.remove(task)
    return routes
```

这个例子让设备按顺序各选一次。仓库内的 [matching.py](../practice/algorithms/matching.py) 则把所有空闲设备与可行任务放到同一张代价表，用 SciPy 线性指派同时选择。它优先增加有任务的设备数，再考虑优先级和预计移动时间。若想看基于 `snapshot['map']` 原始栅格透传、优先级优先 Regret-2 拍卖与稀缺能力保护的无 OATH 示例，可参考 [demo_regret_auction.py](../practice/algorithms/demo_regret_auction.py)。

### 读懂分配输入

| 字段 | 含义 |
|---|---|
| `api_version`、`seed`、`elapsed_s` | 接口版本 1、实验种子、场景已运行秒数。自写算法如果使用随机数，也应显式使用种子。 |
| `world`、`estimator` | 地面执行真值类型（`grid`）与当前地图预处理/距离估计器信息（名称、摘要、预处理耗时 ms）。 |
| `map`、`obstacles` | 透传的原始占据栅格元信息（`path` 指向本轮只读 `occupancy.npz`、`resolution`、`origin`、`robot_radius_m`、`sha256`）与动态障碍列表；需要直接读栅格做区域分割或遮挡分析的论文可直接加载。 |
| `robots[id]` | 设备的坐标、能力、队列、在线状态及正在执行的任务。空中设备还会报告高度、飞行阶段和可用的飞控状态。 |
| `tasks[id]` | 任务编号、优先级、状态、目标点、设备对象及前置任务。类型 1 为拍照，2 为激光，3 为空中观测。 |
| `alternatives`、`completed_by` | 可选航拍方案与已完成目标的执行设备。车机互选时同一目标只派一次，见 [choice](LAB_PLATFORM.md)。 |
| `eligible_tasks` | 这轮可以分配的任务编号。已在执行的任务不在里面。 |
| `costs[robot].first_s[task]` | 当前 `--estimator` 给出的首项预计移动秒数。Python 的 `None` 表示不可达或能力不匹配。0 是合法数值。 |
| `euclidean_costs[robot]` | 始终透传的纯直线欧氏代价表（与 `costs` 结构一致）。 |
| `costs[robot].next_s[a][b]` | 批量上限大于 1 时，从任务 a 到 b 的预计时间。缺项或空值不用。 |
| `costs[robot].limit` | 这台设备最多能接几项。空中执行器固定每次一项。 |
| `costs[robot].reach_s[task]` | 地面设备到该任务地面点的预估秒数（跨能力或不可达为 `None`）；空中设备等同 `first_s`。 |
| `task_distances_m` | 当前 `--estimator` 给出的待派地面任务两两距离矩阵（米，不可达为 `None`）。 |
| `pending_suppliers[task]` | 每个待派任务当前有哪些在线设备具备执行能力，用于稀缺能力评估。 |
| `flight.sites`、`evidence` | 可用空中点位和已核验任务的本机证据路径。纯地面场景没有 `flight`。 |

返回值是由设备编号映射到有序任务列表的字典。例如 `{"robot": ["P04"], "robot_2": ["P06"], "uav_1": ["A08"]}`。空闲设备可以不出现在结果里。每轮先验证整份输出，再一次性写入队列。重复任务、越权设备、物理不可达路径和超长队列都会被拒绝。一直返回空字典会导致实验超时。

## 练习二，增加一个动态任务程序

```bash
bash robotnik.sh lab run review --mode oath \
  --program practice/oath/programs/ground_air_review.py --step
```

[review.yaml](../practice/experiments/review.yaml) 开局只有 G08 和 L01，单独运行这个场景只做这两项。跟踪程序后会看到以下因果顺序。

1. 一号车提交 G08 照片或明确标注的模型回执。二号车可以并行扫 L01。
2. 程序发现 G08 已通过核验，而且 N08 对准同一设备，提出 A08。
3. 平台核对能力和点位，再分给无人机。无人机完成一次观测并返航。到达目标点或收到降落指令本身都不足以确认任务成功。
4. 程序读取 A08 的回执，确认已落地且关联 G08，再提出 R08。二号车接到补扫任务。

`decide(snapshot)` 每次可以返回 `None` 或一项提议。它可以看到任务与已核验证据，分配代价表由 `allocate` 专用。以下代码片段展示依赖关系。

```python
def decide(snapshot):
    if snapshot.get("flight", {}).get("profile") not in ("model", "sitl", "gazebo"):
        return None
    if "G08" in snapshot["evidence"] and "A08" not in snapshot["tasks"]:
        return {"operation": "add_task",
                "data": {"id": "A08", "type": "aerial", "site": "N08",
                         "priority": "high", "review_of": "G08"}}
    return None
```

- `add_task` 添加唯一编号。地面任务提供 `type` 为 `normal` 或 `special`，并给出 `xy`。空中任务只接受已配置的 `site`。
- `set_priority` 修改待派任务，数据包含 `id` 和 `priority`。可选 `low`、`normal`、`high`。
- `cancel_visit` 提交当前设备与任务编号 `robot` 和 `id`。执行器确认结束前，原任务仍属于原设备。
- `review_of` 只能引用已完成的任务。用同一设备对象的 `equipment` 字段检查空地复核关系。按时间插入的任务写在 YAML，依赖证据的任务交给程序。

## 练习三，真正读取图像

[image_review.py](../practice/oath/programs/image_review.py) 用 Pillow 读取 G08 地面照片，再通过 `evidence["A08"]` 指向的回执找到同目录的 `frame.png`。对比度用灰度标准差表示。低于示例阈值 45 时，把补检改为高优先级。这个数只为了演示条件分支，不能用于判断真实变电设备异常。

程序已经用 [归档照片](results/gazebo-review/) 做过回归，地面图标准差约 51.71，空中图约 40.24，分别产生普通和高优先级。准备好 [共用 Gazebo 环境](PX4.md) 后再运行下列命令。

```bash
bash robotnik.sh lab run review --backend gazebo \
  --program practice/oath/programs/image_review.py \
  --allocator practice/algorithms/matching.py
```

原始运行目录的 `algorithm.log` 记录图像统计。把 `priority(path)` 改成你的模型推理，优先级或是否追加任务由你的研究问题决定。离线模型和独立飞控没有相机图，不要把模拟回执当成图片。当前程序在一次空中任务确认结束后读取图像，尚未提供飞行中的实时图像流接口。

## 保存版本与批跑

先用路径改代码。准备记一组正式结果时，可以安装快照。

```bash
bash robotnik.sh algorithm install practice/algorithms/first_fit.py
bash robotnik.sh algorithm list
```

安装会打印 64 位 SHA-256，并在 `.run/programs/` 保存对应源文件。把输出的整串值传给 `--allocator` 或 `--program`，即可重用该版本。安装不执行代码，运行时只加载本机信任的程序。

```bash
bash robotnik.sh lab batch review --seeds 42 43 \
  --program practice/oath/programs/ground_air_review.py \
  --modes euclid_nearest dijkstra_nearest oath \
  --allocator practice/algorithms/first_fit.py \
  --allocator practice/algorithms/matching.py
```

如果只需要一次观察，读 [single_view.py](../practice/oath/programs/single_view.py)。它等待飞机就绪，仿真时选择 N08。在现场配置下，它只读取操作员明确授权的观察点，没有默认现场目标。在独立软件在环里可以对同一个程序做以下练习。

```bash
bash robotnik.sh algorithm install practice/oath/programs/single_view.py
bash robotnik.sh algorithm install practice/algorithms/matching.py
bash robotnik.sh algorithm list
```

可先查看 [一次已核验的写入与飞行记录](results/sitl-program/)。把下面的两个占位符分别换成前两条命令打印的完整摘要。这样每次复跑都可以对上同一份源代码。请先按 [飞行指南](PX4.md) 准备独立 PX4 软件在环。

```bash
bash robotnik.sh lab run review --backend sitl \
  --program 程序摘要 --allocator 分配器摘要 --out practice/results/single-view
bash robotnik.sh lab check practice/results/single-view --expect G08 L01 one_view
```

核验时指定了预期的第三项 `one_view`。如果由于程序条件不满足而没有航拍，即使两项地面任务都成功，这条检查也会报错。

内置方法和外部方法共用一个任务程序。换了任务程序的实验应另起一组。每轮都保存算法与程序文件快照，优先使用 `run.json` 里的摘要定位版本。

**运行位置和权限。** 这些 Python 文件在宿主机或 Linux 伴随计算机的独立进程运行，PX4 继续负责姿态与位置控制。程序不会被烧录到飞控。进程隔离用于超时和故障处理，不能抵御恶意代码。只运行你审查过的本地文件。模块是单文件，依赖要预先装在同一个 Python 环境里。工作目录为本轮输出目录，不能依赖编辑器的当前目录。

输入最大 16 MiB，输出最大 1 MiB（通过 4 字节长度前缀 `AF_UNIX` 通道传输）。图片和模型权重通过路径读取。实时任务程序异步运行，过期提议作废，默认决策时限 5 秒。内置和外部分配器共用每轮计算预算，默认 5 秒，Gazebo 桥接上限 5 秒，现场上限 2 秒；离线模型支持传 `--decision-timeout 0` 关闭超时限制。详见[预算与多车多机示例](LAB_PLATFORM.md)。耗时过长、非法返回和重复派单都要看 `algorithm.log`、`allocator.log` 与 `events.jsonl`。平台不会悄悄改用另一种算法继续计分。
