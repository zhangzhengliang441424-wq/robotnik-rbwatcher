# X500 双相机挂载检查

![Gazebo 侧视相机拍到的机腹支架、下视相机和前向深度相机](side.png)

在 Gazebo Harmonic 8.16 和 ROS 2 Jazzy 中加载[双相机模型](../../../practice/drone/gazebo/x500_cameras.sdf)和[固定版本的 X500](../../../practice/drone/px4-revisions.txt)。侧视图来自测试场景的独立相机。机腹竖杆连接下视相机，横梁支撑前向深度相机。新增深度组件按 50 g 模拟。两台相机通过固定关节连接机身，支架仅用于显示。

| 测试场景 | 下视 RGB 原图 | ROS 2 记录 | 前向中心深度 |
|---|---|---|---|
| [落在平地](scene.sdf) | [绿色地面](down.png) | [停机数据](report.json) | 3.000001 m |
| [零重力静置，镜头距地 2 m](raised.sdf) | [十字标记](raised-down.png) | [架高数据](raised.json) | 3.000000 m |

墙面位于 Gazebo 的 X = 3.13 m，深度相机位于 X = 0.13 m。每个场景各记录五组下视和五组前视数据。每组按本路图像的时间戳匹配相机内参与 TF。两路没有做像素配准。ROS 坐标沿用变电站的地图平移。下视图能看到地面和居中的十字标记，边缘没有起落架。前向深度取图像中心像素，表中数值来自仿真，不能据此推算实体传感器精度。

## 复核

在仓库根目录执行 `bash robotnik.sh drone setup --host` 和 `bash robotnik.sh drone test` 可离线校验模型、下视像素摘要和深度读数。原始 PNG 保存的是 Gazebo 输出的 RGB 像素。

在有 Jazzy 和 Harmonic 的容器中复测时，把仓库的 `practice` 挂到 `/practice`，把 `.run/px4-gazebo` 挂到 `/opt/rb-px4`，把本目录挂到 `/check`。在有显示服务或 Xvfb 的同一容器内运行以下命令。把 `scene.sdf` 换成 `raised.sdf` 可检查架高场景。

```bash
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="/opt/rb-px4/models:${GZ_SIM_RESOURCE_PATH:-}"
cd /practice
gz sim -s -r /check/scene.sdf &
sim=$!
python3 -B -m drone.ros_sensors &
bridge=$!
python3 -B drone/tests/ros_probe.py --uav-only --frames 5
kill -INT "$sim" "$bridge"
```

本次为独立传感器仿真，没有启动双车或 PX4 飞行任务。已有巡检照片和飞行回执来自改装前的场景。
