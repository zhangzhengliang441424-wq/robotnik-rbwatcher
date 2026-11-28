# Step 2 · 在变电站里手动调度两台 RB-Watcher

第一次练习的目标：在同一个 Gazebo 窗口看到两台车，给二号车发一个巡查任务，途中取消，再把同一个任务交给一号车。第二次练习再做拍照与扫描。新加的 ROS 2 包叫 `station_fleet`。

## 1. 接着上一次的仿真做

先看 Ubuntu 桌面。如果 Gazebo 已经显示变电站和一号车，保留运行世界和一号车的两个终端。如果还开着键盘遥控，在遥控终端按 **k** 停车，再按 **Ctrl+C** 结束遥控。这个终端现在可用来输入命令。

如果从头开始，打开 Ubuntu 桌面终端，执行以下两行进入练习容器。这个终端记作 T1。

```bash
cd "/home/liang/文档/ChatGPT/作业：找项目/robotnik-rbwatcher"
bash robotnik.sh shell
```

在 T1 启动世界，等 Gazebo 窗口显示变电站。

```bash
ros2 launch robotnik_gazebo_ignition spawn_world.launch.py world_path:="$(ros2 pkg prefix --share electrical_substation_world)/worlds/electrical_substation.world" gui:=true
```

**每开一个新的 Ubuntu 终端**，先执行下面这行进入同一个容器。看到 `(rb-lab)` 提示符后再输入 ROS 命令。

```bash
podman exec -it rb-lab bash
```

在 T2 放入一号车，Gazebo 中已有 `robot` 时跳过。

```bash
ros2 launch robotnik_gazebo_ignition spawn_robot.launch.py robot:=rbwatcher robot_id:=robot x:=-19 y:=6 run_rviz:=false
```

**如果只看到 RViz**，在空闲的容器终端执行 `gz service -l | grep -E '^/world/[^/]+/create$'`。有输出说明世界服务已经启动；若仍无 Gazebo 窗口，可在单独终端执行 `gz sim -g` 连接正在运行的世界。没有输出时先看 T1 是否还在加载或报告错误。看到变电站后再放车。

## 2. 放入二号车，只检查这一步

在 T3 执行下面一行，保留该终端。

```bash
ros2 launch robotnik_gazebo_ignition spawn_robot.launch.py robot:=rbwatcher robot_id:=robot_2 x:=-19 y:=4 run_rviz:=false
```

两台车的出生点相距 2 米。看 Gazebo 左侧实体树，应有 `robot` 和 `robot_2`。还可在空闲容器终端读二号车的一条里程计消息来确认底盘在更新。

```bash
ros2 topic echo --once --qos-reliability best_effort /robot_2/robotnik_base_control/odom --field header
```

## 3. 编译练习包，再启动两套导航

在空闲容器终端编译一次。出现 `1 package finished` 后再继续。

```bash
cd /practice/fleet_ws
colcon build --packages-select station_fleet --symlink-install
source /practice/fleet_ws/install/setup.bash
ros2 interface show station_fleet/srv/ManageTask
```

**从这一步起，每个使用 `station_fleet` 的新终端**，进入容器后都要执行 `source /practice/fleet_ws/install/setup.bash`，让当前终端找到刚编译的包。

在 T4 启动一号车的激光转换、AMCL 定位和 Nav2 导航。

```bash
ros2 launch station_fleet navigation.launch.py robot_id:=robot
```

在 T5 启动二号车的同一套功能。

```bash
ros2 launch station_fleet navigation.launch.py robot_id:=robot_2
```

如果上一阶段还运行着一号车的 SLAM、激光转换、导航或巡逻，先在对应终端取消巡逻并结束这些节点，保留 Gazebo 和放车终端，避免同一台车有两套定位或导航。想分别观察三个组件时，可以给上面的启动命令分别加 `component:=scan`、`component:=localization`、`component:=nav2`，各用一个终端。同一台车的整套启动和分组件启动选一种。

双车实验使用官方保存的地图和 AMCL。两台车共用地图坐标系 `robot_map`，各有自己的里程计和车体坐标系。默认初始位置对应上述出生点和朝向。如果之前手动把车开走了，请在 RViz 将 Fixed Frame 设为 `robot_map`，将 **2D Pose Estimate** 工具的 Topic 设为对应车辆的 `/robot/initialpose` 或 `/robot_2/initialpose`，在地图上按住实际位置、朝车头方向拖动并松开。可添加对应的 `/robot/map` 或 `/robot_2/map`，以及该车的 `front_laser/scan`，观察激光与墙体是否对齐。需要单独打开 RViz 时可用 `rviz2`。

## 4. 打开任务终端，看清谁能接任务

T6 运行分配节点，保持运行。启动它后，两台车会等待你的指令。

```bash
ros2 run station_fleet dispatcher
```

T7 用来输入任务命令。先查两台车是否就绪。下面三条逐条执行。

```bash
ros2 lifecycle get /robot/bt_navigator
ros2 lifecycle get /robot_2/bt_navigator
ros2 service call /fleet/status std_srvs/srv/Trigger '{}'
```

前两条应显示 `active [3]`。最后一条中，两台车都应有 `idle`、数值型 `xy`、`nav=True`。刚启动时可稍等再查。若显示 `xy=missing/stale`，确认 Gazebo 正在播放，再检查对应车辆的定位和激光。

| 任务名 | 到点后做什么 | 哪台车能接 |
|---|---|---|
| `access_check` | 到达通道巡查点 | 两台都可以 |
| `cabinet_photo` | 到达示例拍照点，收到一帧新的前置 RGB 图像 | 一号车 |
| `aisle_scan` | 到达示例扫描点，收到一帧新的激光点云 | 二号车 |

两台车用的是同一款模型，这里通过软件定义巡检能力。一号车的导航前进速度上限为 0.50 m/s，二号车为 0.25 m/s，两台车都使用激光导航。坐标是教学示例点，拍照和扫描记录传感器时间戳，后续需要留存原始数据时可以用 rosbag 单独录制。

## 5. 亲手做一次中途改派

**以下操作都在 T7 输入。** 先给速度较慢的二号车派通道巡查，观察 Gazebo 中哪台车开始移动。

```bash
ros2 service call /fleet/assign station_fleet/srv/ManageTask "{task_id: access_check, robot: robot_2}"
```

**车还在途中时**，取消这个任务。

```bash
ros2 service call /fleet/cancel station_fleet/srv/ManageTask "{task_id: access_check}"
```

查一次状态。看到 `access_check: canceled (robot_2)` 后进行下一条。如果还是 `canceling`，再查一次；如果已经 `succeeded`，表示二号车先到达终点，这一轮没有发生中途改派。

```bash
ros2 service call /fleet/status std_srvs/srv/Trigger '{}'
```

把同一个巡查点交给一号车。

```bash
ros2 service call /fleet/assign station_fleet/srv/ManageTask "{task_id: access_check, robot: robot}"
```

观察一号车开始移动、二号车停留，最终状态应为 `access_check: succeeded (robot)`。任务返回的 `accepted=True` 仅表示调度请求受理，到达以最终状态为准。

## 6. 让程序自动选车，同时做两种任务

等上一轮结束，依次在 T7 输入两条命令，第一台开始移动时就可以发第二条。这次省略 `robot`。

```bash
ros2 service call /fleet/assign station_fleet/srv/ManageTask "{task_id: cabinet_photo}"
ros2 service call /fleet/assign station_fleet/srv/ManageTask "{task_id: aisle_scan}"
```

再运行 `/fleet/status`。一号车应接拍照，二号车应接扫描；到点收到有效数据后，各自留下带 `stamp_ns` 的 `succeeded`。到点后 15 秒仿真时间内没有新数据会显示 `failed: sensor timeout`。你还可以只取消其中一个任务，观察另一台继续。

分配器先筛选具备能力、空闲且可导航的车，再比较“当前位置到任务点的直线距离 ÷ 该车的速度上限”。对两台都能执行的 `access_check`，预计耗时短的车会中选。车忙时请求会被拒绝，可以在释放后重发。位置、速度和技能保存在 `fleet_ws/src/station_fleet/config/station.yaml`。调整后在任务空闲时重新启动受影响的导航和分配节点。

## 结束实验

若车还在执行任务，先在 T7 取消，并查询最终状态。按 T6、T5、T4 的顺序在对应终端按 Ctrl+C，即可结束调度和导航。保留 T1–T3 可以继续在同一场景练习。退出整个仿真时再结束两个放车终端，最后结束世界终端。
