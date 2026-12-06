# 功能与入口索引

所有命令均在仓库根目录、已加载 ROS Noetic 和本仓库环境的终端执行。
实机功能先启动驱动；仿真功能先启动相应场景。使用者手动选择功能，不同时运行多个飞行控制器。

## 实机与比赛

| 功能 | 入口 |
| --- | --- |
| 实机驱动 | `roslaunch rmtt_driver rmtt_bringup.launch` |
| 实机控制台 | `./scripts/open_uav_real_console.sh` |
| 比赛程序 | `./scripts/start_uav_real_program.sh` |
| 独立裁判 | `./scripts/start_uav_referee.sh` |
| 俯视地图与回放 | `./scripts/open_uav_map.sh`，见 [地图说明](MAP_DEBUG.md) |
| 空地协同 | `roslaunch rmtt_air_ground air_ground.launch`，见 [包说明](../src/competition/rmtt_air_ground/README.md) |
| 键盘遥控 | `roslaunch rmtt_teleop rmtt_teleop_key.launch` |
| 手柄遥控 | `roslaunch rmtt_teleop rmtt_teleop_joy.launch` |
| AprilTag 定位辅助 | `roslaunch rmtt_apriltag detection.launch` |

## 仿真与回归

| 功能 | 入口 |
| --- | --- |
| 原无人机场景 | `./scripts/start_sim.sh` |
| 原仿真任务程序 | `./scripts/start_uav_program.sh` |
| 当前比赛主控流程回归 | `tools/run_flow_sim.py`，见 [回归说明](SIMULATION_FLOW_TESTS.md) |
| Tianbot 小车仿真 | `roslaunch tianbot_mini simulation.launch` |
| 小车导航示例 | `roslaunch tianbot_mini demo_sim_navigation.launch` |
| 小车 SLAM | `roslaunch tianbot_mini slam.launch` |
| 小车 AMCL | `roslaunch tianbot_mini amcl.launch` |
| 仿真人脸跟踪 | `roslaunch rmtt_sim_tracker rmtt_face_tracker.launch` |
| 仿真标签跟踪 | `roslaunch rmtt_sim_tracker rmtt_tag_tracker.launch` |
| 仿真穿环示例 | `roslaunch rmtt_sim_tracker rmtt_smach_to_pass.launch` |

这些入口各有对应的场景与配置，不需要同时启动。原仿真流程与当前比赛主控回归入口均保留。

## 其他示例

| 功能 | 入口或源码 |
| --- | --- |
| 原圆环跟踪 | `roslaunch rmtt_tracker rmtt_circle_tracker.launch`，见 [说明](../src/legacy/rmtt_tracker/README_circle_tracker.md) |
| 人脸跟踪 | `roslaunch rmtt_tracker rmtt_face_tracker.launch` |
| 标签跟踪 | `roslaunch rmtt_tracker rmtt_tag_tracker.launch` |
| 手势控制 | [gesture_control.py](../src/legacy/rmtt_tracker/scripts/gesture_control.py) |
| 二维码相机示例 | [qrcode.py](../src/legacy/rmtt_tracker/scripts/qrcode.py) |
| TF 教学 | `roslaunch learning_tf2 learning_tf2.launch` |
| 圆环视频回放 | [replay_ring_video.py](../tools/replay_ring_video.py) |

示例保留原依赖与配置需求；索引表示入口存在，不代表已在当前设备逐项实测。

## 文件路径约定

仓库内部文件使用相对路径，ROS 包资源使用 `$(find 包名)` 或包查找接口。
需要引用仓库外的本机文件时，用 `/private/...` 表示路径占位，例如：

```bash
# /private 是示例占位目录，请替换为实际日志位置。
./scripts/open_uav_map.sh --log /private/ros/log/latest
```

不要把占位路径写成运行时硬编码。ROS 话题和服务名不是文件路径，保持原有命名。
