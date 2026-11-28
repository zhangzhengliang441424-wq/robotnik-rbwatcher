# OATH 独立复现

第一阶段复现任务分配。入口为 `run.py`。它基于同级参考仓库执行作者的 Halton、Dijkstra、聚类、CWA 和 MILP，并提供带实际载荷约束的论文模型实现。两种模式均以离散事件推进虚拟车辆。实验运行、接口和源码差异详见 [架构](../../docs/ARCHITECTURE.md) 和 [实验记录](../../docs/PROGRESS.md)。

## 重跑

在项目根目录执行。当前机器的参考仓库和 Python 虚拟环境已经就绪。换机器时，克隆下列固定提交，再在独立虚拟环境安装 [依赖锁](requirements.lock)。Gurobi 使用本机合法的受限非生产许可证，求解器无许可证时会报错。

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
bash robotnik.sh start fleet
bash robotnik.sh status fleet
podman exec rb-fleet bash -lc 'source /practice/fleet_ws/install/setup.bash; python3 /practice/oath/probe_station.py /practice/results/oath-station-sites.csv'
```

两车 `nav=True` 时运行点位校验。输出路径须是新文件。脚本从实际占据栅格提取站内候选点，对每个点调用两台 Nav2 全局规划器。结果包含 8 个普通和 4 个特殊候选点。路径长度为规划距离，接入后需要使用导航结果和实际轨迹验证巡检到点与行驶距离。

第二阶段地图预检可增加 `--map-snapshot /practice/results/station-occupancy.npz` 保存实际地图。回到宿主项目根目录，就可以从同一张地图和点位 CSV 生成无碰撞 Halton 路网。

```bash
ref="$(realpath ../references/OATH_Planner)"
v="$(realpath ../references/oath-env)/bin/python"
"$v" practice/oath/station_roadmap.py practice/results/station-occupancy.npz practice/results/oath-station-sites.csv "$ref" practice/results/station-roadmap-local
```
