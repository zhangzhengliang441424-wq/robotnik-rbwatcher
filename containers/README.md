# 仿真环境的构建方式

独立无人机从仓库根目录执行 `bash robotnik.sh drone setup`。需要另做论文调度实验时，用 `bash robotnik.sh oath-setup --gazebo`。两者共享同一套仿真资源。普通桌面环境不用选择镜像文件。启动脚本负责获取工作坊、准备构建上下文、选择镜像、检查已有飞控包。算法和任务配置都放在 `practice/`，不随镜像冻结，改算法后无需重编 ROS。

| 条件 | 构建文件 | 用途 |
|---|---|---|
| Podman 或常见 Docker 存储驱动 | [Workshop.Containerfile](Workshop.Containerfile) | 在官方 Jazzy 桌面镜像上分步安装系统依赖、编译工作坊。与原来的分层流程相同 |
| 普通镜像缺少运行层 | [Cyclone.Containerfile](Cyclone.Containerfile) | 在基础镜像上加装 Cyclone DDS、Xvfb |
| Docker 使用 VFS | [WorkshopVfs.Containerfile](WorkshopVfs.Containerfile) | 用官方 `ros:jazzy-ros-core` 起步，在一层中装 ROS Base、RViz、Gazebo、Nav2、工作坊和 Cyclone DDS。两个标签指向同一镜像 |
| Docker 使用其他驱动，显式设置了构建用公共 CA | [WorkshopVfs.Containerfile](WorkshopVfs.Containerfile) | 保留 `osrf/ros:jazzy-desktop` 基础镜像。使用 BuildKit 临时挂载公共 CA，两个标签同样共用镜像 |

普通桌面可以分层缓存。Docker 的合并构建需要启用 BuildKit。工作坊源码或构建脚本发生变化时，合并构建可能重跑整层。修改 `practice/` 下的算法、场景和实验配置不会触发这一步。

## 看到“磁盘空间不足”时

先查驱动、Docker 目录和镜像大小。在 Docker 守护进程所在的机器上查看对应卷的可用空间。

```bash
docker info --format '{{.Driver}} {{.DockerRootDir}}'
docker system df
docker image inspect localhost/liang-rbwatcher:jazzy --format '{{.Size}}'
df -h
```

VFS 会复制每层文件系统。即使镜像已构建成功，创建容器时仍可能需要接近两份额外副本，另加 PX4 编译与日志所需的空间。`docker system df` 显示的逻辑大小不能代表真实的磁盘占用。如果创建容器时报 `no space left on device`，先检查可用空间，避免连续重试。已有镜像需要切换到新构建方式时，先确认有足够空间，再用 `bash robotnik.sh build`。保留已有实验结果和自己仍需使用的镜像。

[本项目的构建记录和验证边界](../docs/PLATFORM_RESULTS.md#15-在-32-gb-的-vfs-主机上重新构建)

## 只在可信代理环境需要

若宿主机可以正常验证 GitHub 的 HTTPS 证书，而构建容器中的 `rosdep` 提示证书链不受信任，先由管理员确认代理和信任链。只有在主机的公共 CA 列表确实包含正确证书时，才能把它临时传给 Docker 构建。

```bash
RB_BUILD_CA=/etc/ssl/certs/ca-certificates.crt bash robotnik.sh drone setup
```

此设置要求提供 PEM 格式的公共信任列表。**不要提供私钥、客户端身份证书或访问令牌。** Docker 桌面镜像只在安装步骤通过 BuildKit 的临时挂载使用该文件。PX4 构建容器只读挂载它，场景资源下载也使用同一证书列表。启动仿真时不会传入该挂载。此设置不会更改宿主机、Docker 镜像仓库、Podman 构建器或 Python 软件源本身的信任策略。

若以前编译的镜像需要完整更新，执行 `bash robotnik.sh build`，然后重新运行准备命令。检查现有缓存时，启动器会单独核对工作坊挂载、两个镜像标签、场景人物模型、PX4 版本和模型文件。新的 PX4 仿真包通过检查后才会替换原目录。

[先飞一趟](../docs/DRONE.md) · [返回 PX4 指南](../docs/PX4.md) · [实验顺序](../docs/EXPERIMENT_GUIDE.md) · [验证记录](../docs/results/verification/)
