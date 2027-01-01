# AGENTS.md — 异构机器人协同论文复现平台工作规范

本文件面向后续接手的智能体（Codex、Antigravity 等）和开发者，规定仓库边界、启动命令、云端开发到本地 Ubuntu 桌面 Gazebo + PX4 验证的适配规则，以及复现一篇新论文的标准步骤。详细中文说明与模板见 [`docs/PAPER_REPRODUCTION_STEPS.md`](docs/PAPER_REPRODUCTION_STEPS.md)。

## 1. 仓库定位与严格边界

- **研究方向**：异构多机器人（地面 RB-Watcher + 空中 PX4 X500）协同任务分配、动态调度与重规划。
- **当前主工作分支**：`chore/env-setup`。所有论文复现平台改动均提交并推送至此分支（切勿强推 `main` 或误推其他分支）。
- **禁止改动的底层模块（保持稳定黑盒）**：
  - Nav2 启动与参数：`practice/fleet_ws/src/station_fleet/launch/navigation.launch.py` 及所有 Nav2 YAML。
  - 行为树与工作坊单车任务：`rbwatcher_behaviors`、`practice/task8-goal.yaml`、`practice/fleet_ws/src/station_fleet/config/equipment-inspection.xml`、`practice/fleet_ws/src/station_fleet/scripts/equipment_patrol`、`practice/fleet_ws/src/station_fleet/scripts/photo_overview.py`。
  - 工作坊补丁与上游源码：`patches/workshop/*`。
  - 低层 PX4 飞控固件与控制环（仅可按需通过任务层接口派发具名观察点）。
- **OATH 零内核依赖（彻底解耦）**：
  - 平台内核已彻底剥离 OATH 的**分配算法**与 **Halton 地图预处理**。
  - **执行真值层完全中立**：Gazebo 模式走原封不动的 Nav2 + PX4；离线模型（`--backend model`）走确定性安全占据栅格最短路（[`practice/oath/grid_world.py`](practice/oath/grid_world.py) 的 `GridNavigation`），零随机采点偏见。
  - OATH 的分配器存放在 [`practice/algorithms/oath.py`](practice/algorithms/oath.py) 和 [`practice/algorithms/oath_scarcity.py`](practice/algorithms/oath_scarcity.py)；OATH 的自适应 Halton 地图预处理存放在 [`practice/estimators/halton_oath.py`](practice/estimators/halton_oath.py)（`--estimator halton_oath`）。
  - 平台默认地图估计器为 **`--estimator euclidean`**（零预处理直线欧氏距离），并内置 `--estimator grid`（确定性占据栅格最短路），同时向 `allocate(snapshot)` 透传原始 `map` 元信息与 `euclidean_costs`。
  - **禁止**在默认 `setup` 或 `test` 中重新引入 `OATH_Planner` 上游仓库下载。
- **禁止删除 `docs/results/**`**：其中的 `verification/constraints-py312.txt` 被 `robotnik.sh` 与 `bootstrap.sh` 直接引用，7 份归档被回归测试校验。

## 2. 云端开发 → 本地电脑 Gazebo + PX4 适配约束

后续复现算法必须在**无 GPU 云端离线模型**和**本地 Ubuntu 桌面 Gazebo + PX4** 两端无缝运行：

1. **单文件自包含插件**：新论文分配器写入 `practice/algorithms/<paper>.py`，新论文地图预处理写入 `practice/estimators/<paper>_map.py`，仅依赖 Python 标准库及 `practice/oath/requirements-live.txt`（锁版本见 `docs/results/verification/constraints-py312.txt`），确保本地 `git pull` 后无需重编 Docker/Podman 镜像或 PX4 即可直接跑。
2. **避免依赖 GUI / GPU**：所有离线调试、批跑和单元测试必须能在无 `DISPLAY` 环境下通过。
3. **兼容本地双车一机 Gazebo 场景**：
   - 支持 `--backend gazebo`（含 `--gui`）的场景：`choice`、`air-ground`、`always-online`、`paired`、`review`、`ground`。
   - `multi`（3 车 + 2 机）**仅支持离线运动模型**，不可用于 Gazebo 或 PX4 SIH。
4. **留意决策预算**：Gazebo 桥接单轮分配上限为 **5 秒**（离线模型可用 `--decision-timeout 0` 不限时）；一次性地图预处理（`action == 'prepare'`）在启动或动态加障碍时单独计时，不占每轮 5 秒决策预算。若论文算法单轮求解超过 5 秒，需同时记录离线不限时结果并注明无法直接实时接入 5 秒 Gazebo 桥接。
5. **保持容器挂载路径兼容**：`/practice` 通过 bind mount 挂载到 `rb-fleet`，新增算法放 `practice/algorithms/`、新增预处理放 `practice/estimators/` 均无需重编 ROS。

## 3. 目录地图与主命令

| 路径 | 职责 |
|---|---|
| `practice/algorithms/` | **新论文分配器入口**：外部 `allocate(snapshot)` 插件（含 `oath.py`、`oath_scarcity.py`、`matching.py`、`air_first.py`、`first_fit.py`、`demo_regret_auction.py`） |
| `practice/estimators/` | **新论文地图预处理入口**：外部 `estimate(request)` 插件（含 `halton_oath.py`、`demo_clearance_astar.py`；内置中立估计器为 `euclidean` 默认、`grid`） |
| `practice/oath/programs/` | 可选外部 `decide(snapshot)` 任务程序插件（动态补检、改优先级、请求取消） |
| `practice/experiments/` | 场景 YAML、场地 YAML（`scenes/`）、批量对照配置（`batches/`） |
| `practice/oath/` | 协同调度内核、确定性栅格真值 `grid_world.py`、估计器管理 `estimators.py`、离线实验引擎 `lab.py`、审计 `check_live.py`、归档与报告 |
| `practice/drone/` | 独立 PX4 无人机模块与共用飞行执行器（`air/`、`gazebo/`） |
| `practice/fleet_ws/` | ROS 2 执行桥接（`oath_station`、`dispatcher`）与保留的 Nav2/工作坊接口 |
| `docs/results/` | 已发布并受回归测试锁定的实验归档与依赖约束 |

**主命令（旧 `oath-*` 别名全部继续兼容）：**
- `bash robotnik.sh setup`（别名 `oath-setup`）：准备 `.run/oath-env` 与离线地图（默认 `--map-only`）
- `bash robotnik.sh test`（别名 `oath-test`）：运行离线全量回归测试（含正交估计器消融与 10 轮对照）
- `bash robotnik.sh lab ...`：`list | inspect | plan | run | trace | check | archive | compare | batch`
- `bash robotnik.sh drone ...`：`setup | start | ready | status | fly | test | stop`
- `bash robotnik.sh algorithm ...`：`install <file.py> | list`（同时支持 `allocate`、`decide`、`estimate` 插件）
- `bash robotnik.sh sim` / `sim-air` / `sim-gz` / `sim-ctl` / `sim-map`（旧别名 `oath` / `oath-air` / `oath-gz` / `oathctl` / `oath-map`）

## 4. 复现论文标准步骤（Steps 0–7）

- **Step 0（环境检查）**：
  ```bash
  test ! -e .run/oath/lmco
  bash robotnik.sh setup
  bash robotnik.sh test
  bash robotnik.sh drone test
  ```
- **Step 1（拆分论文）**：地图预处理/距离估计写 `practice/estimators/<paper>_map.py` 的 `estimate(request)`（或直接选用内置 `euclidean`/`grid`）；任务分配/拍卖/匹配/路由写 `practice/algorithms/<paper>.py` 的 `allocate(snapshot)`（可直接读 `snapshot['map']` 原始占据栅格）；依据证据动态加单/改优先级写 `decide(snapshot)`；车队规模/点位/事件写 YAML。**不动底层 Nav2 与行为树**。
- **Step 2（编写插件）**：新建 `practice/algorithms/<paper>.py`（及可选 `practice/estimators/<paper>_map.py`）。检查 `api_version == 1`，随机数必须显式绑定 `seed`；`allocate(snapshot)` 可使用当前估计器提供的 `costs`、`task_distances_m`，也可直接读取 `euclidean_costs`、`map`（`occupancy.npz` 路径/分辨率/原点/半径）与 `obstacles`。IPC 通道为 4 字节长度前缀 `AF_UNIX`（输入 ≤ 16 MiB，输出 ≤ 1 MiB）。
- **Step 3（场景与批次）**：复用 `practice/experiments/` 已有 YAML 或复制新建，确保 `roadmap: native`（默认使用中立确定性 `GridNavigation` 执行世界）。
- **Step 4（离线调试）**：
  ```bash
  bash robotnik.sh lab inspect air-ground
  bash robotnik.sh lab plan air-ground --estimator euclidean --allocator practice/algorithms/<paper>.py
  bash robotnik.sh lab run air-ground --estimator euclidean --allocator practice/algorithms/<paper>.py --step
  ```
- **Step 5（正交消融与多种子批跑）**：用 `--estimators` 与 `--allocator` 正交组合，把“预处理贡献”和“分配算法贡献”彻底拆开（完整复现 OATH 时配 `--estimator halton_oath`）：
  ```bash
  bash robotnik.sh lab batch choice air-ground multi \
    --estimators euclidean grid halton_oath \
    --allocator practice/algorithms/matching.py \
    --allocator practice/algorithms/oath.py \
    --allocator practice/algorithms/<paper>.py \
    --seeds 42
  ```
- **Step 6（核验、归档与本地 Gazebo + PX4 验证）**：
  - 核验归档：`bash robotnik.sh lab check <run_dir>` 与 `bash robotnik.sh lab archive <run_dir> --out <archive_dir>`。
  - 在本地 Ubuntu 桌面电脑拉取 `chore/env-setup` 后无需重编镜像/PX4，直接运行：
    ```bash
    git fetch origin
    git checkout chore/env-setup
    git pull origin chore/env-setup
    bash robotnik.sh setup
    bash robotnik.sh lab run air-ground --backend gazebo --gui \
      --estimator euclidean \
      --allocator practice/algorithms/<paper>.py \
      --out practice/results/<paper>-gz
    ```
- **Step 7（提交前强制检查）**：
  1. `git diff --name-only` 确认**未修改**任何 Nav2、行为树或 `patches/workshop/*` 文件。
  2. `test ! -e .run/oath/lmco` 确认默认环境无 OATH 上游残留。
  3. `bash robotnik.sh test` 与 `bash robotnik.sh drone test` 全部通过。
  4. 提交并推送到 `origin/chore/env-setup`（`practice/results/` 已被 `.gitignore` 忽略）。
