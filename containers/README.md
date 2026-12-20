# 仿真环境的构建方式

日常使用从仓库根目录执行 `bash robotnik.sh oath-setup --gazebo`。普通桌面环境不用选择镜像文件。启动脚本负责获取工作坊、准备构建上下文、选择镜像、检查已有飞控包。算法和任务配置都放在 `practice/`，不随镜像冻结，改算法后无需重编 ROS。

| 条件 | 构建文件 | 用途 |
|---|---|---|
| Podman 或常见 Docker 存储驱动 | [Workshop.Containerfile](Workshop.Containerfile) | 在官方 Jazzy 桌面镜像上分步安装系统依赖、编译工作坊。与原来的分层流程相同 |
| 普通镜像缺少运行层 | [Cyclone.Containerfile](Cyclone.Containerfile) | 在基础镜像上加装 Cyclone DDS、Xvfb |
| Docker 使用 VFS，或给 Docker 指定了构建用公共 CA | [WorkshopVfs.Containerfile](WorkshopVfs.Containerfile) | 使用 Docker BuildKit 的只读构建上下文，在同一层中装依赖、编译工作坊和配置运行环境。两个镜像标签共用同一份内容 |

VFS 为每层复制文件系统，在小磁盘上可能连空工作目录都会占用数 GB。合并步骤减少了复制，但任一构建输入发生变化都可能重跑整层。普通桌面使用分层缓存。Docker 的合并构建需要启用 BuildKit。可用 `docker info --format '{{.Driver}}'` 查看驱动，`docker system df` 和 `df -h` 分别查看容器用量和实际可用空间。VFS 启动容器时仍可能额外复制整个文件系统。

## 只在可信代理环境需要

若宿主机可以正常验证 GitHub 的 HTTPS 证书，而构建容器中的 `rosdep` 提示证书链不受信任，先由管理员确认代理和信任链。只有在主机的公共 CA 列表确实包含正确证书时，才能把它临时传给 Docker 构建。

```bash
RB_BUILD_CA=/etc/ssl/certs/ca-certificates.crt bash robotnik.sh oath-setup --gazebo
```

此设置要求提供 PEM 格式的公共信任列表。**不要提供私钥、客户端身份证书或访问令牌。** Docker 桌面镜像只在安装步骤通过 BuildKit 的临时挂载使用该文件。PX4 构建容器只读挂载它，场景资源下载也使用同一证书列表。启动仿真时不会传入该挂载。此设置不会更改宿主机、Docker 镜像仓库、Podman 构建器或 Python 软件源本身的信任策略。

若以前编译的镜像需要完整更新，执行 `bash robotnik.sh build`，然后重新运行准备命令。检查现有缓存时，启动器会单独核对工作坊挂载、两个镜像标签、场景人物模型、PX4 版本和模型文件。新的 PX4 仿真包通过检查后才会替换原目录。

[返回 PX4 指南](../docs/PX4.md) · [实验顺序](../docs/EXPERIMENT_GUIDE.md) · [验证记录](../docs/results/verification/)
