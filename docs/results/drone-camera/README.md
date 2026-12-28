# 把航拍图里的两台车放回地图

这一轮只运行独立的 [Python 飞行示例](../../../practice/drone/examples/inspect_station.py)和[只读 ROS 2 订阅器](../../../practice/drone/tests/ros_probe.py)。X500 到 N01 取图。两台 RB-Watcher 停在[启动文件](../../../practice/fleet_ws/src/station_fleet/launch/platform.launch.py)设定的起点。先观察下图中间的两台车。

[![从 N01 拍到的两台 RB-Watcher](flight/f41b339224994a73b043a1e6c0153d31/frame.png)](flight/f41b339224994a73b043a1e6c0153d31/frame.png)

## 1. 找到同一帧

[飞行回执](flight/f41b339224994a73b043a1e6c0153d31/observation.json)记录的图像时间为 35.2 仿真秒。从 [135 组 ROS 2 采样](ros-camera.json)里，按图像时间戳和解码后的 RGB8 字节摘要查找，结果恰好一帧一致。PNG 文件自身的 SHA-256 用来检查文件完整性，和解码像素的 SHA-256 用途不同。

相机内参来自 Gazebo 的 CameraInfo，焦距约 269.97 像素，主点为 (320, 240)。ROS 订阅器同时检查图像、内参的时间戳、尺寸和坐标系，并在每一帧的时间查询光学坐标系到 `robot_map` 的变换。匹配时刻的相机位置约为 (1.058, −1.036, 11.099) m。[地面快照](ros-ground.json)另记录了起飞前的三个匹配时刻。

## 2. 手动选两个像素

以 640 × 480 原图左上角为起点，向右增加 u，向下增加 v。给出两台车在画面中的近似中心。读入相机内参，把像素转为相机射线，再用该帧的 TF 把射线转到地图坐标，求与 `z = 0` 平面的交点。

| 车 | 手工像素 (u, v) | 地面投影 (X, Y) m | 设定起点 (X, Y) m | 两点距离 |
|---|---|---|---|---|
| 一号车 | (295, 267) | (−0.0373, 0.0163) | (0, 0) | 0.041 m |
| 二号车 | (344, 267) | (−0.0370, −1.9980) | (0, −2) | 0.037 m |

两车的设定起点取自仿真世界坐标 (−19, 6) 和 (−19, 4)，再用地图平移量 (+19, −6) 换算。**表格只检验单帧坐标关系。** 像素由人选取，机器人有高度，车体中心未必就在地面上。起点是配置值，飞行位姿来自仿真真值。不能据此评价目标检测、估计器或实机定位精度。

## 3. 在自己的电脑上复核

在仓库根目录操作，只需 Python 环境，不会启动仿真或连接飞控。

```bash
bash robotnik.sh drone setup --host
bash robotnik.sh drone check docs/results/drone-camera --expect N01
```

然后执行[像素投影示例](../../../practice/drone/examples/project_pixel.py)。第二次把 `--pixel 295 267` 改成 `--pixel 344 267`。

```bash
.run/drone-env/bin/python -m practice.drone.examples.project_pixel docs/results/drone-camera --pixel 295 267
```

想做自己的感知实验，可以让目标检测模型输出像素坐标。非零高度的水平面用 `--plane-z` 给出已知高度。没有深度或已知几何时，单个像素不能确定三维位置。示例只处理本仿真的无畸变针孔相机和向下视线，输出用于离线分析，不派车或派飞。

## 4. 自己重新采集

先按[无人机步骤](../../DRONE.md)启动场景，等 `drone ready` 后，把 `ros_probe.py` 放在一个额外终端里运行。下例直接从宿主机调用已经启动的 Docker 容器，若使用 Podman，替换命令开头的 `docker`。输出文件应选择新名字。

```bash
docker exec rb-fleet bash -ec 'source /opt/ros/jazzy/setup.bash; source /practice/fleet_ws/install/setup.bash; python3 -B /practice/drone/tests/ros_probe.py --frames 135' > .run/ros-camera.json
```

订阅器在采集时不会立刻退出。趁它在运行，在原来的终端 B 立即执行下面的命令。

```bash
python3 -m practice.drone.examples.inspect_station N01
```

等两个程序都结束后，用 `drone stop` 关闭仿真。再把投影命令中的归档目录换成自己的 `practice/results/<本轮名称>` 并加 `--report .run/ros-camera.json`。一次会话有多趟时用 `--token` 区分。采样窗口必须覆盖取图时刻。加载速度和飞行时间会变化，可按需要增加 `--frames`。新画面应重新选像素。

[本次版本](session.json)来自 GitHub 第二份检出 `4750a76`。飞行期间未改动工作树。被动订阅器单独从 `ec1f71e` 输入容器。ROS 帧记录不包含实际画面，只保存像素摘要、时间戳与变换。世界来源见 [Robotnik 电站场景与机型说明](../../SHARED_GOALS.md)。
