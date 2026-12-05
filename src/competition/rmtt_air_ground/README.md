# 空地协同（独立接入）

真实无人机继续使用现有启动流程；本包只控制 Gazebo 小车。
复用原示例的场景、小车模型与 `show_tello.py` 位置同步。
无人机显示模型不加载飞行控制器或相机插件。

首次添加包后编译：

```bash
cd /home/yl/my_project/uav_competition
source /opt/ros/noetic/setup.bash
CCACHE_DIR=/tmp/rmtt-air-ground-ccache catkin_make_isolated --merge --only-pkg-with-deps rmtt_air_ground
source devel_isolated/setup.bash
roslaunch rmtt_air_ground air_ground.launch
```

与真实飞机连接同一个 ROS master，在启动实机任务前打开。
不要同时运行旧的 `sim_real.launch` 或其他小车速度发布节点。
若已经运行旧场景，只启动跟随：`roslaunch rmtt_air_ground follow.launch`；
旧场景的仿真时钟需另行核实，不推荐在实机任务运行中切换时钟。

行为：首次收到 `/pose` 和 `/tianbot_mini/odom` 后开始跟随；
只使用 XY，转到目标方向后前进，进入停车距离后停车。
无人机位置停止更新后保留最后目标，小车可继续到达终点。
这也意味着定位中断时小车仍前往最后位置，不代表无人机仍在那里。
关闭节点会发送停车指令。

坐标沿用原例：定位毯 `/pose` 的 XY 直接对应 Gazebo world；
小车原模型使用 `odometrySource=world`，因此里程计与目标使用同一组世界坐标。
不需要从飞行起点扣偏移，不使用无人机的机体坐标或高度。
直接跟随不做小车避障；无人机导航绕雷达逻辑仍由原任务负责。

仅新增 `config/follow.yaml` 中三个小车参数：最大速度、转向增益、停车距离。
不修改无人机配置、穿环/导航代码、裁判或 `score.py`。
