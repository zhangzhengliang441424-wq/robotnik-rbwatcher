# 2026-12-20 复测记录

以下是开发人员的验证记录，仍需独立复核。日志保留测试名称、输出和失败时可追踪的版本。仓库绝对路径已改为相对路径，临时串口目录写为 `<temporary>`。

| 版本和实际运行位置 | 验证内容 | 日志 |
|---|---|---|
| [c01eacc](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/c01eacc2d001aab61c574a3e06bebd38b42fc56c) · `practice/results/fresh-regression-d` | 83 项自动测试、6 种动态行为、10 轮离线比较共 95 项、PX4 SIH 接力 4/4、两轮虚拟串口 | [完整输出](integrated-c01eacc.txt) · [独立测试](companion-bench.json) · [联合测试](joint-bench.json) |
| 同一版代码的 ROS 2 Jazzy 容器 | 两种定位配置的 Nav2 到点参数一致，RViz 标记可按 ROS 消息编码和解码。仿真归档重建的画面有 2,408 个路网节点、12,668 个边顶点 | [容器内输出](ros-c01eacc.txt) |
| [45295d7](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/45295d7431e9237b021ceb5e9d925f28266b18b7) · 第二份 GitHub 克隆的 `practice/results/clean-release-e` | 86 项自动测试、6 种动态行为、10 轮离线比较共 95 项。比第一行增加 7 份归档核验和 2 项仿真包缓存测试 | [完整输出](clean-45295d7.txt) |
| [35bafe3](https://github.com/zhangzhengliang441424-wq/robotnik-rbwatcher/commit/35bafe383c30e6ccba79e8ee9e49f9d076fa38d5) · 同一份 GitHub 克隆的 `practice/results/clean-release-f` | 88 项自动测试、6 种动态行为、10 轮模型对照共 95 项。新增检查覆盖 VFS 镜像复用、标签恢复、场景资源缓存和构建证书传递 | [完整输出](clean-35bafe3.txt) |

第一行的空中任务由 PX4 内置仿真执行，地面车辆由模型回放。虚拟串口中，轨迹为理想跟踪、相机用替代图，联合测试再用模拟的地面适配器处理两车任务。均未连接实体设备。第二行使用临时的 ROS 基础镜像加装工作坊依赖。后两行的缓存测试通过替代容器引擎和 Git 命令验证安装顺序，测试本身不会拉取镜像或控制现有容器。

## 需要和这次复测使用同一套 Python 库时

[依赖版本表](constraints-py312.txt) 来自第二份克隆的 `.run/oath-env`，宿主机使用 Linux x86-64、CPython 3.12.14。已核对依赖关系，并在已有该环境和地图时停用 PyPI 索引重跑了下面的准备步骤。在**新克隆**的根目录执行以下命令，可以固定当时的 14 个 Python 包版本。第一次下载仍需联网。常规练习按新手指南安装即可。

```bash
PIP_CONSTRAINT="$PWD/docs/results/verification/constraints-py312.txt" bash robotnik.sh oath-setup
```

该设置仅用于宿主机巡检环境。不要把它全局导出给 PX4 编译、原论文优化求解、容器构建或其他 Python 项目。它没有固定操作系统、硬件、编译器或传感器时序，也不保证每次仿真用时一致。

## 复跑

按[环境准备](../../EXPERIMENT_GUIDE.md#0-准备一次)完成基础安装，在仓库根目录执行以下命令。输出目录须为新目录。

```bash
bash robotnik.sh oath-test --out practice/results/verify-01
```

再按 [PX4 独立仿真](../../PX4.md#2-只验证飞控时使用独立-px4) 准备飞控软件在环。可在没有其他高负荷仿真的 Linux 环境验证两个虚拟串口流程。

```bash
bash robotnik.sh oath-test --sitl --bench --out practice/results/verify-02
```

[返回证据索引](../) · [容器内两项测试的命令](../../PLATFORM_ARCHITECTURE.md#改动后怎样验证) · [查看失败记录和试验边界](../../PLATFORM_RESULTS.md)

## Jazzy 桌面镜像的构建验证

[构建日志摘录](desktop-35bafe3.txt) 保留了官方桌面基础镜像的内容摘要、工作坊 27 个包、安装后检查和生成的镜像标签。运行 `oath-setup --gazebo` 时，宿主机已装好 Python 依赖和预先编译的 PX4 Gazebo 仿真包。该命令实际构建工作坊镜像、复核已安装的飞控和模型文件。没有宣称同一次命令从零编译了 PX4。

原来的分层方式在这台 Docker VFS 主机上因剩余空间不足中止。第一轮合并构建又因容器无法验证此环境下 GitHub 的代理证书，在 `rosdep update` 失败。后续仅给构建步骤临时挂载宿主机已信任的公共 CA 文件，证书验证保持启用。最终两个镜像标签均为 `9300286aaff9`。使用其他环境时，按[容器说明](../../../containers/)决定是否需要该配置。常规分层文件通过 BuildKit 静态检查，当前机器未完整运行 Podman 或普通 Docker 存储驱动下的分层构建。

这份镜像在本机完成了构建，但首次启动 G08 实验时，Docker VFS 在复制容器文件系统时报告 `no space left on device`。没有启动 ROS、派车或起飞。仅本轮构建产生的相关镜像和缓存随后按 ID 回收。该日志只证明构建结果。
