# 论文复现标准步骤（云端开发 + 本地 Gazebo / PX4 实跑）

本手册供研究者与后续智能体（Codex / Antigravity 等）按步骤复现新的异构机器人协同论文。简版约束与自动加载规则见根目录 [`AGENTS.md`](../AGENTS.md)。

> **研究边界原则**：本平台只围绕**异构多机器人任务分配、调度与动态重规划**做实验对比。底层 Nav2、行为树（`rbwatcher_behaviors`、`task8-goal.yaml`、`equipment-inspection.xml`）、工作坊补丁（`patches/workshop/*`）以及单车巡检脚本（`equipment_patrol`、`photo_overview.py`）均作为稳定底座保留，**复现论文时不要修改**。

---

## Step 0：环境初始化与健康检查

**云端无头环境（Ubuntu 24.04 / Python 3.12）** 与 **本地 Ubuntu 桌面电脑** 均执行：

```bash
test ! -e .run/oath/lmco          # 确认未依赖 OATH 上游仓库
bash robotnik.sh setup            # 安装 .run/oath-env 与离线地图（默认 --map-only）
bash robotnik.sh test             # 运行全量离线单元测试与 10 轮对照回归
bash robotnik.sh drone test       # 运行无人机适配与协议单元测试
```

- **关于 OATH**：OATH 已从平台内核剥离，作为独立外部插件放在 `practice/algorithms/oath.py` 和 `practice/algorithms/oath_scarcity.py`，默认 `setup` / `test` 不会下载 `OATH_Planner`。
- **关于环境变量**：`robotnik.sh` 已默认设置 `OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`，保证求解器可复现；若直接调用 Python 请显式加上这两个变量。

---

## Step 1：拆解论文并映射到平台接口

先判断论文中的每个模块对应哪个文件，**不要改平台内核和底层导航/行为树**：

| 论文模块 | 放到哪里 | 是否需要动平台内核 / 底层 |
|---|---|---|
| 任务分配、拍卖、匹配、集群路由、RL 调度策略 | `practice/algorithms/<paper>.py` 的 `allocate(snapshot)` | 不需要 |
| 基于图像/点云证据触发补检、改优先级、请求取消 | `practice/oath/programs/<paper>.py` 的 `decide(snapshot)` | 不需要 |
| 车队数量、速度、能力、任务点、下线/加单事件 | `practice/experiments/*.yaml` 与 `scenes/*.yaml` | 不需要 |
| 多组实验配对矩阵与对比种子 | `practice/experiments/batches/*.yaml` | 不需要 |
| Nav2 规划器、行为树、工作坊检测、PX4 飞控闭环 | 原样保留 | **禁止改动** |

---

## Step 2：编写独立分配器插件 `practice/algorithms/<paper>.py`

### 2.1 输入 `snapshot` 字段速查表（`api_version == 1`）

| 字段 | 含义 |
|---|---|
| `api_version` | 固定为 `1`（插件开头应做版本校验） |
| `seed`、`elapsed_s` | 当前路网种子与仿真已运行秒数（插件内随机数务必用 `seed`） |
| `eligible_tasks` | 当前可分配的任务 ID 列表（不含执行中/已完成任务） |
| `tasks[tid]` | 任务详情（`kind`: 1=拍照, 2=激光, 3=空中；`priority`；`pickup`；`equipment`；`review_of` 等） |
| `robots[rid]` | 全部设备状态（`xy`、`speed`、`capability`、`mobility`、`online`、`active`、`queue` 等；已剔除 `truth_xyz` 防作弊） |
| `alternatives`、`completed_by` | 车机互选的替代视角映射与已完成任务的执行设备 |
| `costs[rid]['limit']` | 该空闲设备本轮最多可接任务数（无人机固定为 `1`） |
| `costs[rid]['first_s'][tid]` | 该设备执行任务 `tid` 的预估秒数（`None` 表示能力不匹配或不可达） |
| `costs[rid]['next_s'][a][b]` | `limit > 1` 时从任务 `a` 串联到 `b` 的预估转移秒数 |
| `costs[rid]['reach_s'][tid]` | 地面设备到该任务地面点的预估秒数；空中设备等同 `first_s` |
| `task_distances_m` | 待派地面任务两两之间的路网距离矩阵（米，不可达为 `None`） |
| `pending_suppliers[tid]` | 每个待派任务当前有哪些在线设备具备执行能力（稀缺能力评估用） |
| `flight`、`evidence` | 飞行计划与已核验任务的本机证据路径（纯地面场景无 `flight`） |

### 2.2 返回格式与约束

- 返回 `{空闲设备ID: [有序任务ID, ...]}`，无任务的设备直接省略。
- **原子校验**：同一任务不得重复分配、不得超过 `costs[rid]['limit']`、不得分给 `first_s[tid] is None` 的设备；任意一项非法或超时，平台整批拒绝并报错。
- **IPC 通道限制**：内核通过 4 字节长度前缀 `AF_UNIX` 隔离进程调用插件（输入上限 **16 MiB**，输出上限 **1 MiB**）。
- **依赖限制**：只使用 Python 标准库和 `practice/oath/requirements-live.txt`（锁版本见 `docs/results/verification/constraints-py312.txt`），确保本地 Ubuntu 桌面可直接复用 `.run/oath-env`，无需重编容器或 PX4。
- **决策预算兼容**：离线模型默认 5 秒，可用 `--decision-timeout 0` 关闭限制；**Gazebo 桥接上限为 5 秒**，若论文打算上 Gazebo + PX4 实跑，需同时测出 ≤ 5 秒时的表现（或另行标注）。

### 2.3 最小可运行模板

```python
"""Paper <NAME> allocator plugin. Single self-contained Python module."""


def allocate(snapshot):
    if snapshot['api_version'] != 1:
        raise ValueError('Unsupported platform API')
    remaining = set(snapshot['eligible_tasks'])
    routes = {}
    for rid in sorted(snapshot['costs']):
        first_s = snapshot['costs'][rid]['first_s']
        candidates = [tid for tid in remaining if first_s[tid] is not None]
        if not candidates:
            continue
        # 在此替换为论文的任务评分/拍卖/匹配/优化逻辑
        best = min(
            candidates,
            key=lambda tid: (
                0 if snapshot['tasks'][tid]['priority'] == 'high' else 1,
                first_s[tid],
                tid,
            ),
        )
        routes[rid] = [best]
        remaining.remove(best)
    return routes
```

参考仓库现有示例：[`first_fit.py`](../practice/algorithms/first_fit.py)、[`matching.py`](../practice/algorithms/matching.py)、[`air_first.py`](../practice/algorithms/air_first.py)、[`oath.py`](../practice/algorithms/oath.py)、[`oath_scarcity.py`](../practice/algorithms/oath_scarcity.py)。

---

## Step 3：配置场景与批量实验 YAML

| 场景名 | 车队与能力 | 是否支持本地 Gazebo + PX4 | 说明 |
|---|---|---|---|
| `choice` | 2 车 + 1 机，支持 `G08` 车机互选 | 支持 | 验证异构互选最简场景 |
| `air-ground` | 2 车 + 1 机，含二号车下线/恢复与加单 | 支持 | 动态协同与重派主场景 |
| `always-online` | 同 `air-ground`，去掉下线事件 | 支持 | 故障影响配对对照 |
| `paired` | 2 车 + 1 机，同设备双视角协同 | 支持 | 支持 RViz / `sim-ctl select_target` |
| `review` | 2 车 + 1 机，接力复核 | 支持 | 配合 `decide(snapshot)` 程序使用 |
| `ground` | 2 车纯地面 | 支持 | 纯地面基准对照 |
| `multi` | 3 车 + 2 机 | **仅离线模型** | 扩展规模调度实验 |

需要自定义场景时，复制 `practice/experiments/choice.yaml` 或 `air-ground.yaml` 并保持 `roadmap: native`（免上游依赖）。

---

## Step 4：云端离线快速调试

```bash
# 1. 查看场景设备、任务和事件时间表
bash robotnik.sh lab inspect air-ground

# 2. 只跑第 1 轮，检查代价表与算法首轮输出（生成 decision.json）
bash robotnik.sh lab plan air-ground --allocator practice/algorithms/<paper>.py

# 3. 离线单步跑完全程（回车步进，c 连续，q 退出）
bash robotnik.sh lab run air-ground \
  --allocator practice/algorithms/<paper>.py \
  --step --out practice/results/<paper>-debug
```

排查异常时依次检查输出目录里的 `decision.json`、`allocations.jsonl`（插件完整输入输出）、`allocator.log`（异常堆栈）和 `events.jsonl`。

---

## Step 5：多场景多种子同条件批量对照

固定场景、种子与预算，把论文算法与基线放在同一批次（**按需加入或省略 `oath.py`**）：

```bash
# 先用 --dry-run 确认组合，再去掉 --dry-run 执行
bash robotnik.sh lab batch choice air-ground multi \
  --modes dijkstra_nearest \
  --allocator practice/algorithms/matching.py \
  --allocator practice/algorithms/oath.py \
  --allocator practice/algorithms/<paper>.py \
  --seeds 42 43 44 45 46
```

- 离线算法求解较慢时可加 `--decision-timeout 0`；如需对比严格实时预算，保留默认 `5`。
- 常用实验组合可固化到 `practice/experiments/batches/<paper>.yaml`，用 `--config` 调用。
- 完成后打开输出目录下的：
  - `summary.csv` / `by-method.csv`（配对种子均值、标准差、完工时间、行程、架次、决策耗时 ms）
  - `report.html`（可展开每轮派单时间线的交互报告）

---

## Step 6：同步到本地 Ubuntu 桌面电脑跑 Gazebo + PX4

1. **云端验证完毕后提交并推送到 `origin/codex/oath-9-air-ground`**（参见 Step 7）。
2. **在你的本地 Ubuntu 桌面电脑**拉取最新版本（**无需重编 Docker/Podman 镜像或 `.run/px4-gazebo`**，只要本地之前已经构建过一次）：

   ```bash
   git checkout codex/oath-9-air-ground
   git pull origin codex/oath-9-air-ground
   bash robotnik.sh setup
   ```

   > `robotnik.sh` 会自动优先使用 `.run/oath-env` 与 `.run/oath/occupancy.npz`，即使你本机残留旧的 `../references/oath-env` 也不会冲突；旧 `oath-*` 命令别名继续可用。
   > 如果你的本机是第一次构建 Gazebo + PX4 镜像，才需要运行 `bash robotnik.sh setup --gazebo`（见 [`docs/PX4.md`](PX4.md)）。

3. **方式 A：一键自动冷启动跑一轮并归档（推荐用于论文数据）**

   ```bash
   # 加 --gui 在本地桌面打开 Gazebo 和 RViz 窗口；去掉 --gui 则无头加速跑
   bash robotnik.sh lab run air-ground --backend gazebo --gui \
     --allocator practice/algorithms/<paper>.py \
     --out practice/results/<paper>-gz
   ```

   完成后核验与归档（含真值误差、定位误差和图像 SHA-256）：

   ```bash
   bash robotnik.sh lab check practice/results/<paper>-gz
   bash robotnik.sh lab archive practice/results/<paper>-gz --out practice/results/<paper>-gz-archive
   ```

4. **方式 B：交互式分终端调试（适合边看地图边注入故障/障碍）**

   - 终端 A：`bash robotnik.sh sim-gz --scenario air-ground --allocator practice/algorithms/<paper>.py`
   - 终端 B：`bash robotnik.sh sim-ctl status`、`bash robotnik.sh sim-ctl start`、`bash robotnik.sh sim-ctl pause`、`bash robotnik.sh sim-ctl release`
   - 结束后：`bash robotnik.sh stop fleet`

   （独立飞控 SIH 不带 Gazebo 场景，对应命令为 `bash robotnik.sh sim-air`。）

---

## Step 7：智能体提交前强制核验清单

1. **边界检查**：`git diff --name-only` 确认没有修改 Nav2、行为树、`patches/workshop/*`、`equipment_patrol`、`photo_overview.py`。
2. **无上游依赖检查**：`test ! -e .run/oath/lmco` 通过。
3. **测试全绿**：`bash robotnik.sh test` 与 `bash robotnik.sh drone test` 退出码均为 `0`。
4. **可审计性**：如需固化正式实验结果，先 `bash robotnik.sh algorithm install practice/algorithms/<paper>.py` 记录 SHA-256，仅把轻量的算法文件、YAML 与经 `lab archive` 校验过的摘要放入仓库（原始大体积 `practice/results/` 保持 Git 忽略）。
5. **推送分支**：提交并推送到 `origin/codex/oath-9-air-ground`。
