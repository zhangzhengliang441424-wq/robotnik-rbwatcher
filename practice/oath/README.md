# OATH 独立复现

> 想从零搭建巡检实验，先读 [分步指南](../../docs/EXPERIMENT_GUIDE.md)。要把新的论文方法接到同一套车队，读 [算法接口](../../docs/ALGORITHM_GUIDE.md)。无人机和共用场景见 [PX4 指南](../../docs/PX4.md)。本页保留取送货原型、原三模式命令与课堂演示。

第一阶段复现任务分配。入口为 `run.py`。它基于同级参考仓库执行作者的 Halton、Dijkstra、聚类、CWA 和 MILP，并提供带实际载荷约束的论文模型实现。两种模式均以离散事件推进虚拟车辆。实验运行、接口和源码差异详见 [平台架构](../../docs/PLATFORM_ARCHITECTURE.md) 和 [复核结果](../../docs/PLATFORM_RESULTS.md)。

## 给老师现场演示

先按[分步指南](../../docs/EXPERIMENT_GUIDE.md)准备 Python 环境和仿真镜像（`bash robotnik.sh setup`、`bash robotnik.sh build`）。在有图形桌面的机器上打开仓库根目录，选择“终端 → 新建终端”，运行以下命令。

```bash
bash 演示.sh
```

默认优先使用项目内的 `.run/oath-env`，也兼容旧版 `../references/oath-env`。地图优先沿用已有的对齐快照，找不到时改用 `.run/oath/occupancy.npz`。需要指定时设置 `OATH_PYTHON` 和 `OATH_MAP`。

课堂演示使用 Gazebo 真值定位，展示重点是 OATH 任务分配。保持终端打开。先看 **Gazebo Sim** 里的两台巡检车，再用 **Alt+Tab** 切到 **OATH 双车巡检** 地图。地图上的 P01 至 P08 是本轮的八个任务点，一号车和二号车协作拍照，P03、P06 的激光扫描由二号车完成。终端每隔一段时间显示完成数。

结束后会自动打开本轮 `samples` 文件夹。双击 PNG 展示到点拍摄的照片，PCD 是特殊任务保存的激光点云。每次演示的数据单独保存在 `practice/results/老师演示-日期-时间/`。

## 重跑

这段使用作者完整代码和 [独立依赖锁](requirements.lock)，与在线巡检的轻量环境分开。若还没有同级参考目录，在项目根目录执行以下准备命令。已有目录时先核对提交和虚拟环境，无需重复克隆。

```bash
mkdir -p ../references
git clone https://github.com/NancyLi02/OATH_Planner.git ../references/OATH_Planner
git -C ../references/OATH_Planner checkout --detach e92537df9adab63200cdb9e55116c73e2df90c23
python3 -m venv ../references/oath-env
../references/oath-env/bin/python -m pip install -r practice/oath/requirements.lock
```

Gurobi 使用本机合法的受限非生产许可证，求解器无许可证时会报错。

```bash
ref="$(realpath ../references/OATH_Planner)"
v="$(realpath ../references/oath-env)/bin/python"
dest="practice/results/oath-stage1-$(date +%Y%m%d-%H%M%S)"
mkdir "$dest"
"$v" practice/oath/run.py --upstream "$ref" --scenario official --mode upstream --out "$dest/official-upstream"
"$v" practice/oath/run.py --upstream "$ref" --scenario official --mode paper --out "$dest/official-paper"
"$v" practice/oath/run.py --upstream "$ref" --scenario two --mode paper --out "$dest/two-paper"
"$v" practice/oath/verify.py "$dest" "$ref"
```

参考仓库是 [OATH_Planner e92537d](https://github.com/NancyLi02/OATH_Planner/tree/e92537df9adab63200cdb9e55116c73e2df90c23)。如需初始化依赖，可在提供 pip 的隔离 Python 3.14 环境中执行 `python -m pip install -r practice/oath/requirements.lock`。

- `halton.png` 显示采样和无碰撞路网，`clusters.png` 显示首轮任务簇。
- `distances.csv` 给出取货、送货和起点的 Dijkstra 距离，`capabilities.csv` 给出能力向量与 L1 归一化向量。
- `bids.csv` 给出每轮簇成员、构成、距离、匹配度及评分。 `assignments.csv` 记录簇中标、选中任务、实际求解的取送顺序、峰值载荷和求解墙钟耗时。
- `rounds.csv` 和 `events.csv` 保留待分配和锁定的过程，`result.json` 汇总结果。虚拟执行时间以单位速度和路网长度计算。墙钟耗时使用 `perf_counter()` 测量。

## 变电站接入前的点位校验

```bash
mkdir -p practice/results/oath-station-roadmap-aligned
bash robotnik.sh start fleet truth_map_tf:=true gui:=false rviz:=false
bash robotnik.sh status fleet
podman exec rb-fleet bash -lc 'source /practice/fleet_ws/install/setup.bash; python3 /practice/oath/probe_station.py /practice/results/oath-station-roadmap-aligned/targets.csv --map-snapshot /practice/results/oath-station-roadmap-aligned/occupancy.npz'
```

两车 `nav=True` 时运行点位校验。输出路径须是新文件。脚本从实际占据栅格提取站内候选点，对每个点调用两台 Nav2 全局规划器。结果包含 8 个普通和 4 个特殊候选点。路径长度为规划距离，接入后需要使用导航结果和实际轨迹验证巡检到点与行驶距离。

快照来自两台在线地图服务。fleet 中的世界点换算为 robot_map 时，坐标加上 (19, −6) 米。回到宿主项目根目录，就可以从同一张地图和点位 CSV 生成无碰撞 Halton 路网。

```bash
ref="$(realpath ../references/OATH_Planner)"
v="$(realpath ../references/oath-env)/bin/python"
"$v" practice/oath/station_roadmap.py practice/results/oath-station-roadmap-aligned/occupancy.npz practice/results/oath-station-roadmap-aligned/targets.csv "$ref" practice/results/oath-station-roadmap-aligned
```

## 在 Gazebo 运行 OATH 双车巡检

从同一份已有地图和已验证点位启动。终端保持运行，Gazebo 和 RViz 复用双车平台。模式参数为 `oath`、`euclid_nearest` 或 `dijkstra_nearest`。使用同一初始条件比较时，每轮重启场景。

```bash
bash robotnik.sh oath --mode oath --max-batch 1
```

另一个终端确认两台车 `nav=True`，然后下发任务。旧容器如果在更新前启动，先在空闲时执行 `bash robotnik.sh stop fleet`，再运行上面命令重编译执行接口。

```bash
bash robotnik.sh status fleet
bash robotnik.sh oathctl start
bash robotnik.sh oathctl status
```

也可以运行 `bash robotnik.sh console`，输入 `o start`、`o status` 等命令。暂停只暂停新目标派发，正在执行的任务安全完成。结束后暂停、确认两车无活动任务，再用 `release` 释放原控制台的执行权。

```bash
bash robotnik.sh oathctl pause
bash robotnik.sh oathctl resume
bash robotnik.sh oathctl add_task '{"id":"extra1","type":"special","xy":[0,-4]}'
bash robotnik.sh oathctl set_priority '{"id":"extra1","priority":"high"}'
bash robotnik.sh oathctl offline '{"robot":"robot"}'
bash robotnik.sh oathctl online '{"robot":"robot"}'
bash robotnik.sh oathctl fail_task '{"robot":"robot_2"}'
bash robotnik.sh oathctl inject_obstacle '{"xy":[3,-2],"size":[0.6,0.6]}'
bash robotnik.sh oathctl reset '{"mode":"dijkstra_nearest"}'
bash robotnik.sh oathctl release
```

障碍坐标使用 `robot_map`，障碍会同时出现在 Gazebo 和 OATH 图中。带实体障碍的实验通过停止并重新启动双车场景重置。路径断连的任务显示 `blocked`，缺乏技能的任务显示 `impossible`。失败任务最多尝试 3 次，收到 Nav2 终态后才释放执行令牌。

ROS 2 里 `/oath/command` 为控制服务，`/oath/status` 和 `/oath/roadmap` 是供可视化消费的最新 JSON 快照。数据在 `practice/results/oath-live-*/`，感知证据在 `practice/results/session-fleet-*/oath-evidence/`。默认取自 `practice/results/oath-station-roadmap-aligned/` 的地图快照及点位。也可以用 `OATH_MAP` 和 `OATH_SITES` 指定预检生成的其他地图与 CSV。

离线 MAPD 可用 `run.py --max-batch 1` 独立控制每批锁单数。实验的载货峰值约束仍由车辆容量决定。实际巡检路径采用无送货节点的开放序列 MILP，在宿主虚拟环境用 SciPy HiGHS 求解，Gazebo 容器继续使用原来的 ROS 和 Nav2。

若验证站内长距离点位，从空闲且已停止的场景选择长航程 Nav2 配置，再启动 OATH。

```bash
bash robotnik.sh start fleet long_routes:=true
bash robotnik.sh oath --mode oath --max-batch 1
```

该选项使用 Smac 2D 和 Regulated Pure Pursuit，保留 AMCL、轮式驱动、传感器和碰撞检查，并沿用案例八的仿真地面接缝调整。与其他分配基线比较时应使用相同 Nav2 配置。当前四点基线结果来自原 Nav2 配置，长航程结果在进度文档单独记录。

`bash robotnik.sh start fleet truth_map_tf:=true` 是 Gazebo 定位诊断配置。它用仿真实际位姿校正 `robot_map` 到各车里程计坐标系的变换，仍保留轮式底盘、Nav2 和传感器。与 AMCL 配置的结果分别报告。

需要打开 Antigravity 的 RViz 叠加层时，可在运行中的场景另开终端执行。

```bash
podman exec -d rb-fleet bash -lc 'source /practice/fleet_ws/install/setup.bash; exec python3 /practice/oath_review/oath_rviz_viz.py'
podman exec -d rb-fleet bash -lc 'source /practice/fleet_ws/install/setup.bash; exec rviz2 -d /practice/oath_review/oath_viz.rviz'
```

## 三模式动态 Gazebo 对照

已运行 `bash robotnik.sh oath-setup` 的用户可直接用 `.run/oath-env/bin/python` 作为下面的 `v`。无窗口环境在命令后追加 `--headless --timeout 1200`。新版批跑只清理本轮创建的容器。已有 `rb-fleet` 时请先确认手上的实验是否可以结束。

以下命令逐组启动新场景，以相同的 Gazebo 真值地图变换、地图快照、八点任务、速度、初始位姿和批次上限运行。每组到达终态后保存日志并关闭场景。请在已有双车任务结束后运行。

```bash
v="$(realpath ../references/oath-env)/bin/python"
"$v" -u practice/oath/run_gazebo_dynamic.py \
  --out "practice/results/oath-dynamic-$(date +%Y%m%d-%H%M%S)"
```

事件时间从巡检开始累计。15 仿真秒在 (-2.0, -1.5) 加入 0.6×0.6 米 Gazebo 方障碍，20 秒新增特殊任务 D01，22 秒将 D01 提为高优先级，35 秒软下线一号车，43 秒恢复。场景通过同一真实 ROS 服务发信号，分别记录目标时间、请求时间和确认时间。可通过 `--timeline` 传新的事件文件，通过 `--mode` 选一组重跑。

汇总目录保存 `gazebo_dynamic_benchmark.csv`、事件时间表和三组 ROS 日志。每组结果目录保存机器人轨迹、实际事件、传感器索引、终态及障碍注入前后的 Nav2 障碍层检查。对照结果按单次 Gazebo 运行报告。

## 稀缺能力消融模式

`oath_scarcity` 在连通分量内按任务类型再聚类。若机器人是某项待派任务唯一在线且可达的供应者，它对可由其他在线车辆覆盖的另一类簇施加 4 倍竞标代价。惩罚只影响竞标分。原优先级层次和可达性仍起作用。独占任务已分配或完成时，惩罚自动解除。其他车辆下线或不可达时，该机器人仍可接普通任务。

以下命令从项目根目录运行已验证的实验入口。Gazebo 每轮使用独立冷启动。

```bash
v="$(realpath ../references/oath-env)/bin/python"
out="practice/results/oath-scarcity-$(date +%Y%m%d-%H%M%S)"
"$v" practice/oath/benchmark_scarcity.py --out "$out/offline"
"$v" -u practice/oath/run_gazebo_dynamic.py --mode oath_scarcity --static --out "$out/gazebo-static"
"$v" -u practice/oath/run_gazebo_dynamic.py --mode oath_scarcity --out "$out/gazebo-dynamic"
"$v" practice/oath/benchmark_scarcity.py --out "$out" --live-baselines \
  practice/results/oath-review-stage2/gazebo_benchmark_8pt.csv \
  practice/results/oath-stage6a-dynamic-20261128/gazebo_dynamic_benchmark.csv
```

合并步骤从各原始事件与轨迹重算指标，并把新增消融组与既有三组输出到新目录。包含 `generalist_ordinary_tasks` 及任务编号。该指标把通才车在特殊队列清空后协同收尾的普通任务一起计入。按任务时间顺序判断是否实际占用了稀缺资源。

## 验证真实 AMCL 定位

在 VS Code 打开仓库根目录。从集成终端运行以下命令。试验脚本冷启动双车平台、检查两套 AMCL 及其 TF 发布状态、执行一轮巡检，并在试验结束时关闭平台。

```bash
v=.run/oath-env/bin/python
out="practice/results/oath-amcl-$(date +%Y%m%d-%H%M%S)"
"$v" -u practice/oath/measure_amcl.py --headless \
  --sites practice/oath/fixtures/station-eight.csv \
  --map .run/oath/occupancy.npz --out "$out/eight" --timeout 1200

"$v" -u practice/oath/measure_amcl.py --headless \
  --sites practice/oath/fixtures/station-twelve-offline.csv \
  --map .run/oath/occupancy.npz --out "$out/twelve" --timeout 1200
```

两条命令分别运行八点和十二点实验，可以单独运行。需要图形界面时去掉 `--headless`。运行使用 `truth_map_tf:=false long_routes:=true`。 `localization.csv` 记录只读的 Gazebo 实际位置、AMCL 输出与导航所用地图 TF。 `summary.json` 中 Gazebo 行驶里程取自实际位置逐段积分。定位误差分位数只用时间戳相差不超过 0.20 秒的样本。 `trajectory.csv` 则是原调度器使用的地图 TF 轨迹，估计误差和跳变也会影响其累计里程。

`attempt_positions.csv` 用时间戳最接近执行终态的 Gazebo 位姿计算实际到点误差与 TF 偏差。试验时限内未全数完成时保留任务状态、轨迹、执行日志及已完成的采样文件，命令返回非零。

起点接图逻辑位于 [core.py](core.py) 的 `Roadmap.robot_distance()` 和 [station_roadmap.py](station_roadmap.py) 的 `StationRoadmap.recovery_visible()`。在 [inspection.py](inspection.py) 的 `InspectionFleet.snapshot()` 可查看接图状态。运行后在 `events.jsonl` 搜索 `graph_snap`，可看到实际用恢复起点出价并取得任务的记录。

### 障碍设备区十点演示

在工程根目录运行 `bash 演示.sh obstacle [mode]`（默认 `oath`，可选 `euclid_nearest`、`dijkstra_nearest`、`oath`、`oath_scarcity`；默认八点入口仍为 `bash 演示.sh`）。该入口使用 Gazebo 真值定位（`truth_map_tf:=true`），先等待 1.5 秒待 RViz 分簇观察节点就绪后再启动任务，使首轮分簇外框与当前分簇同时可见并居中对准变压器走廊。

无桌面或批量对照场景可在 `run_gazebo_dynamic.py` 追加 `--headless`（向平台追加 `gui:=false rviz:=false`；默认交互模式仍保持仅 `truth_map_tf:=true`）。十点静态与十一任务动态四模式对照（`gazebo-static-aligned` 与 `gazebo-dynamic-aligned`）与独立审计按以下命令运行，每组输出目录需保持新名称：

```bash
py="$(realpath ../references/oath-env)/bin/python"
sites=practice/oath/fixtures/station-obstacle-showcase.csv
map=practice/results/oath-station-roadmap-aligned/occupancy.npz
out=practice/results/oath-stage7-obstacle-showcase
export OATH_RECORD_TRUTH=1  # 各轮保存 Gazebo 实体位姿，供 P05 停靠审计
args=(--headless --sites "$sites" --map "$map" --timeout 600 --mode euclid_nearest --mode dijkstra_nearest --mode oath --mode oath_scarcity)
"$py" -u practice/oath/run_gazebo_dynamic.py "${args[@]}" --static --out "$out/gazebo-static-aligned"
"$py" -u practice/oath/run_gazebo_dynamic.py "${args[@]}" --timeline practice/oath/fixtures/obstacle-showcase-events.json --out "$out/gazebo-dynamic-aligned"
"$py" practice/oath_review/verify_obstacle_7.py --static-subdir gazebo-static-aligned --dynamic-subdir gazebo-dynamic-aligned
```
