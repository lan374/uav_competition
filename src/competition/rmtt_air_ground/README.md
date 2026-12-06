# 空地协同

将真实无人机的 `/pose` 同步到 Gazebo，并驱动虚拟小车跟随无人机的水平位置。
复用原场景、小车模型和位置显示脚本；独立于实机飞行主控。

## 启动

完成仓库全量构建并加载环境后，先启动实机驱动，再另开终端运行：

```bash
roslaunch rmtt_air_ground air_ground.launch
```

已有兼容场景时，可只启动跟随节点：

```bash
roslaunch rmtt_air_ground follow.launch
```

同一时刻只运行一套小车控制器。所有节点使用同一个 ROS master；master 重启后，
重新启动整个 `air_ground.launch`。需要频繁重启驱动时，可先单独运行并保持 `roscore`。

## 接口与参数

- 输入：无人机 `/pose`、小车 `/tianbot_mini/odom`。
- 输出：小车 `/tianbot_mini/cmd_vel`。
- 使用定位毯 XY 作为 Gazebo world 坐标，不使用无人机高度控制小车。
- 获取定位后开始直接跟随，进入停车距离后停车；不保存无人机路径、不做小车避障。
- 定位停止更新时保留最后目标；任务结束后仍接收新定位，目前没有终点锁定。

[config/follow.yaml](config/follow.yaml) 提供最大速度、转向增益和停车距离三个参数。
[launch/air_ground.launch](launch/air_ground.launch) 提供场景和跟随的完整入口。

接入过程与历史排查见 [开发记录](../../../docs/history/AIR_GROUND_NOTES.md)。
