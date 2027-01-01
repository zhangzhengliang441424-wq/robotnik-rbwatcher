# 在同一平台比较双车和无人机调度算法

[算法接口](ALGORITHM_GUIDE.md) · [共享目标联合复核](SHARED_GOALS.md) · [批量实验](EXPERIMENT_GUIDE.md)

## 用一个目标检验自己的算法

[choice](../practice/experiments/choice.yaml) 有两个目标。G08 允许用小车拍照或无人机在 N08 航拍，L01 必须由有激光能力的车扫描。目标数始终是两个。选择哪台设备、是否要飞、完成时间和车程由算法和执行结果决定。

在 Ubuntu 24.04、Python 3.12 的仓库根目录执行。第一次安装需要联网。下面几步使用离线运动模型，不启动 ROS、飞控或容器。

```bash
bash robotnik.sh setup --map-only
bash robotnik.sh lab inspect choice
bash robotnik.sh lab plan choice --allocator practice/algorithms/air_first.py
bash robotnik.sh lab batch choice multi --modes dijkstra_nearest \
  --allocator practice/algorithms/air_first.py --seeds 42 43
```

打开批次目录的 `report.html` 和 `summary.csv`。查看每轮 `checked-tasks.csv` 中的 robot、type 与 evidence，确认目标的完成方式。外部算法还记录每轮 `allocations.jsonl`。算法示例 [air_first.py](../practice/algorithms/air_first.py) 优先让空闲飞机选择可执行的任务，再由其他设备挑选预计耗时短的目标，仅用来展示接口。

要加入 OATH（[oath.py](../practice/algorithms/oath.py)）和稀缺能力保护（[oath_scarcity.py](../practice/algorithms/oath_scarcity.py)）基线，在完成 `bash robotnik.sh setup` 后即可直接用[平台批次](../practice/experiments/batches/platform.yaml)运行 16 轮（无需下载上游 OATH 代码）。小样本仅用于检验接口和实验流程。也可配合 `--estimator practice/estimators/demo_clearance_astar.py` 与 `--allocator practice/algorithms/demo_regret_auction.py` 试跑无 OATH 示例插件。

```bash
bash robotnik.sh setup
bash robotnik.sh lab batch --config practice/experiments/batches/platform.yaml \
  --allocator practice/algorithms/air_first.py
bash robotnik.sh test
```

## 给一篇论文换场景和分配器

1. 从 [choice.yaml](../practice/experiments/choice.yaml) 复制场景，指定起始 CSV、定时事件和场地文件。路径相对所在 YAML 解析。同一实验内保持输入、种子和计算预算一致。
2. 从 [portable.yaml](../practice/experiments/scenes/portable.yaml) 复制场地文件。`roadmap: native`（以及省略该字段时的默认设置）使用中立、确定性的占据栅格最短路世界 `GridNavigation`（`practice/oath/grid_world.py`），零随机采样且无需下载 OATH 作者代码。地面距离预估通过 `--estimator` 正交选择（默认 `euclidean`、内置 `grid`，或外部插件如 [demo_clearance_astar.py](../practice/estimators/demo_clearance_astar.py) 与 [halton_oath.py](../practice/estimators/halton_oath.py)）；OATH 的 CWA 拍卖已拆为独立外部插件（`--mode oath` / `--mode oath_scarcity`）。旧场景显式配置 `roadmap: upstream` 时才使用原自适应路网，跨路网结果不能直接配对。
3. 将算法放入单个受信任的 Python 文件，实现 `allocate(snapshot)`。从 `costs[设备].first_s[目标]` 读当前可行代价，空值表示不可选。只返回设备到目标编号序列的映射，不要为飞机复制一个新的目标编号。需要动态追加任务时另写 `decide(snapshot)`。模型权重和额外依赖需要单独记录版本。
4. 用 `--allocator` 指向文件，可在批次里重复指定。先用 `lab plan` 看首轮，再用 `lab batch` 比较。单次运行可用 `lab check` 复核和 `lab archive` 归档。批次中失败轮仍留在汇总里，配对统计只用条件一致且全部通过的种子。

### 任选一种方式与联合复核

```yaml
alternatives: {G08: N08}
```

这个字段将初始 CSV 中一个 normal 拍照目标关联到同一 equipment 的具名观察点。任务表保留地面坐标，`snapshot["alternatives"]["G08"]` 给出空中坐标、站点和高度。两种方式共用唯一任务编号、优先级和状态。选择设备后按其运动模型解析实际观察点。已派出的任务不能重复派给另一台设备。取消并确认中断后，任务才重新参与分配。完成设备由 `completed_by` 记录，回执按实际方式核验。激光任务不可用航拍替代。该配置只用于仿真，需由实验设计者确认两种视角满足同一观测要求。

若两份观测缺一不可，使用 [paired](../practice/experiments/paired.yaml) 的 `shared_goal`。它保留地面任务并增加航拍。每个场景只能选择一种语义。需要地面、空中按顺序接力时，继续使用 [review](../practice/experiments/review.yaml) 和任务程序。

### 配置车队

[multi](../practice/experiments/multi.yaml) 使用[三台地面车](../practice/experiments/scenes/three-cars.yaml)和[两架无人机](../practice/experiments/scenes/multi.yaml)。地面车辆逐台填写名称、初始坐标、速度和 capabilities 列表。normal 表示拍照，special 表示激光扫描，兼容旧的 oath_skills。空中设备通过场地的 aircraft 列表填写唯一名称，所有设备名称不得冲突。设置 air 为空并省略 aircraft 可做纯地面对照，此时场景也要去掉所有空中请求。

离线模型给每架飞机独立执行器、任务令牌、状态、航程和回执。各机复用同一飞行计划、起降点和速度，每架次访问一个点。模型不计算多机避碰、起降资源占用、能耗或物理传感器数据。三车两机的结果只能用于调度研究。PX4 软件在环使用一个 uav_1。Gazebo 场地仍对应原双车和至多一个 X500。多机配置在启动这些后端前会被拒绝。实机互锁和人工授权保持独立。

### 计算预算

`--decision-timeout` 的单位为墙钟秒，默认 5。离线模型接受 0.1 到 60 秒。Gazebo 最多允许 5 秒，现场分配上限为 2 秒。实际分配预算记录在 `run.json` 的 allocation_budget_s。任务程序的决策单独计时。

内置和外部分配器都从候选集准备好后计时。外部插件的快照、通信、回调与输入输出日志写入都计入决策时间，进程初始化不计入。内置求解器的多次 MILP 调用共享剩余预算。超时结果不进入执行队列，系统暂停派单并记录 allocator_error。内置库可能在返回时才报告超时，预算不保证在截止时刻强制中止进程。超时样本应保留并单列。

`events.jsonl` 中的 decision_s 是单次决策时间，duration_s 还包含候选筛选与结果校验等派单开销。批次的 mean_decision_ms、max_decision_ms 也统计正常返回空方案的调用。仿真秒、墙钟时间和算法计算时间要分别报告。

首次运行的[批次、回执摘要与回归记录](results/lab-1/)可供复核。
