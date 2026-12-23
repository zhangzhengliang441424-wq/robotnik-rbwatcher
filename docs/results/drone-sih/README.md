# 单独验证 PX4 链路

在提交 `96d521b` 上启动独立 PX4 SIH 四旋翼软件在环。只运行飞控和本地无人机服务，未使用变电站、车、Gazebo、图像、分配器或实体设备。

本次 N01 往返 54.205 秒，PX4 估计的采样位置距目标 0.045 m，记录到降落模式、落地和上锁。回执中的落地高度估计为 −1.188 m，接近本次 1.5 m 的允许偏差。这条链路缺少独立真值，不能据此推断实机高度精度或可靠性。图像和真值实验见[同场双架次](../drone-station/)。

[飞行计划](flight-plan.json) · [飞控文件摘要](flight/simulator.json) · [事件](events.jsonl) · [原始回执](flight/4194144c78df4341adb7335283f1b992/observation.json) · [核验结果](audit.json)

按[无人机指南](../../DRONE.md)准备本地 Python 环境后，可以直接检查这份归档。

```bash
bash robotnik.sh drone check docs/results/drone-sih --expect N01
```
