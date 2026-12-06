# 空地协同接入与日志记录

历史开发记录，不作为当前快速启动入口。使用说明见 [空地协同](../../src/competition/rmtt_air_ground/README.md)。

# 空地协同（独立接入）

真实无人机继续使用现有启动流程；本包只控制 Gazebo 小车。
复用原示例的场景、小车模型与 `show_tello.py` 位置同步。
无人机显示模型不加载飞行控制器或相机插件。

首次添加包后编译：

```bash
# 在仓库根目录执行以下命令
source /opt/ros/noetic/setup.bash
CCACHE_DIR=/tmp/rmtt-air-ground-ccache catkin_make_isolated --merge --only-pkg-with-deps rmtt_air_ground
source devel_isolated/setup.bash
roslaunch rmtt_air_ground air_ground.launch
```

与真实飞机连接同一个 ROS master，在启动实机任务前打开。
不要同时运行旧的 `sim_real.launch` 或其他小车速度发布节点。
若已经运行旧场景，只启动跟随：`roslaunch rmtt_air_ground follow.launch`；
旧场景的仿真时钟需另行核实，不推荐在实机任务运行中切换时钟。

## 启动顺序与重启规则

常规顺序：**实机驱动启动完成 → 空地协同启动完成 → PROGRAM / 裁判就绪 → 手动开始任务**。
所有终端先加载 `/opt/ros/noetic/setup.bash` 和本仓库的 `devel_isolated/setup.bash`。
实机驱动命令：

```bash
roslaunch rmtt_driver rmtt_bringup.launch
```

另一个终端启动协同：

```bash
roslaunch rmtt_air_ground air_ground.launch
```

关键不是两个窗口的绝对先后，而是整个任务始终使用同一个、未重启的 ROS master。
如果 master 是由实机驱动的 roslaunch 自动启动，关闭该启动进程时也会关闭 master。
重新启动驱动会创建新 master；旧 Gazebo 窗口即使仍存在，也不能据此判断节点已重新接入。
此时应先关闭旧 `air_ground.launch`，再在新驱动启动完成后重新启动整个协同入口，
只重启 `ground_follow` 不能保证 Gazebo 服务和位置显示已恢复。

需要反复重启驱动时，可以在最开始用独立终端运行 `roscore` 并保持它运行，
再启动驱动和协同。已有 master 时不用再开第二个 roscore。
单纯重启 PROGRAM、且 master 未退出，不等于必须重启 Gazebo。

开始任务前可在已加载本仓库环境的终端做只读检查：

```bash
rosnode info /ground_follow
rostopic info /pose
rostopic echo -n 1 /tianbot_mini/odom
```

`/ground_follow` 应订阅 `/pose`、`/tianbot_mini/odom`，发布 `/tianbot_mini/cmd_vel`；
`/pose` 的订阅者应包含 `/ground_follow`、`/air_ground_show_drone`。
飞机尚未看到定位毯时没有 `/pose` 数据属于预期，小车此时等待；节点连接不代表已收到位置。

行为：首次收到 `/pose` 和 `/tianbot_mini/odom` 后开始跟随；
只使用 XY，转到目标方向后前进，进入停车距离后停车。
无人机位置停止更新后保留最后目标，小车继续前往该位置；仅当该位置在终点附近时才是继续前往终点。
这也意味着定位中断时小车仍前往最后位置，不代表无人机仍在那里。
关闭节点会发送停车指令。

当前没有读取无人机任务完成状态，也没有锁定终点：落地后若搬动飞机或定位变化，
小车仍会追踪新的 `/pose`。直接追踪也不等于沿无人机已经飞过的路径行驶。
这两项是现有行为说明，不作为此前成功运行失败的证据。

## 已确认的日志对照（2026-12-05）

- `0791b084-f08a-11f1-82f3-2de85fb8df5d`：16:58:43 跟随节点连接 `/pose`，
  16:58:45 连接里程计及 Gazebo 速度接收端；16:59:15 无人机任务完成，
  16:59:48 才断开 `/pose`。以用户确认的成功运行作为对照；日志本身记录了飞机任务及节点连接，
  没有保存小车完整轨迹或到点结果。16:59:15 后 `/pose` 从终点附近变至地图外，不能推断是自主复飞。
- `4ed639c8-f08b-11f1-82f3-2de85fb8df5d` → `7c0a58f2-f08b-11f1-82f3-2de85fb8df5d`：
  协同在 17:08:31 连接旧 `/pose`，17:08:36 断开；17:08:50 驱动创建新 master，
  旧协同没有重新连接新 `/pose`，位置显示同时报 master / Gazebo 服务不可用。
  这是已确认的重启连接问题，不能据此断定跟随坐标正负号错误。

目前没有足够的历史小车数值记录来证明里程计偏移、左右反向或碰撞。
如在连接正常时复现，应同时观测 `/pose`、`/tianbot_mini/odom`、
`/tianbot_mini/cmd_vel` 和 `/gazebo/model_states`，再决定是否修改控制。

坐标沿用原例：定位毯 `/pose` 的 XY 直接对应 Gazebo world；
小车原模型使用 `odometrySource=world`，因此里程计与目标使用同一组世界坐标。
不需要从飞行起点扣偏移，不使用无人机的机体坐标或高度。
直接跟随不做小车避障；无人机导航绕雷达逻辑仍由原任务负责。

仅新增 `config/follow.yaml` 中三个小车参数：最大速度、转向增益、停车距离。
不修改无人机配置、穿环/导航代码、裁判或 `score.py`。
