# 架构与职责

本仓库是一套工作空间、一个 Git 仓库；驱动和比赛程序仍是分别启动的 ROS 进程。

| 模块 | 入口/核心文件 | 职责 |
|---|---|---|
| `rmtt_driver` | `scripts/rmtt_node.py`、原 `rmtt_core.so` | 飞机通信、传感器与驱动指令接口 |
| `rmtt_perception` | `src/rmtt_perception/image_ring.py` | 灰度圆/椭圆拟合、可选帧间跟踪；不发布飞行指令 |
| `rmtt_mission` | `scripts/competition_node.py`、`visual_servo.py` | 实机状态机、ToF 定高、水平图像反馈、唯一比赛控制出口 |
| `rmtt_navigation` | `planner.py`、`scripts/navigation_node.py` | A* 和安全线段检查、路径跟踪，向主控提供候选指令 |
| `rmtt_sim_adapter` | `competition_flow_sim.launch`、`competition_flow_adapter.py` | 当前两阶段主控的独立仿真与受控输入回归；旧 `gate_mission_sim.launch` 仍保留 |
| `rmtt_apriltag` / `apriltag_ros` | `src/localization` / `src/vendor` | 原实机 AprilTag 辅助功能，非新比赛程序的启动依赖 |
| `src/legacy` | 原 `rmtt_tracker` 等 | 旧控制器、评分和示例的来源保存，不由新主流程启动 |

```mermaid
flowchart LR
  Driver[rmtt_driver] -->|image / IMU / ToF / pose| Mission[rmtt_mission]
  Mission -->|最新图像| Vision[rmtt_perception 图像模块]
  Vision -->|本帧椭圆与目标编号| Mission
  Mission -->|路径与取消| Nav[rmtt_navigation]
  Driver -->|pose| Nav
  Nav -->|候选指令与状态| Mission
  Mission -->|cmd_vel / takeoff / land| Driver
```

图像识别由主控的独立定时器调用，`image_ring.py` 并非另一个依赖定位的 ROS 节点。
实机 launch 仅启动主控和导航器；驱动由操作者单独启动。所有话题名称、状态逻辑与前一提交保持一致。

## 配置与资源

- `config/mission.yaml` 链接到 `src/competition/rmtt_mission/config/mission.yaml`，两个入口编辑的是同一文件。
- 相机内参、固定下倾角入口、跟踪开关、控制和地图参数仍在该文件。驱动自身的 camera_info 保留原配置。
- `third_party/PythonRobotics` 是当前规划器使用的源码位置，由规划器按仓库布局定位。
- `src/vendor` 内的 ROS 包参加构建；`archive` 有 `CATKIN_IGNORE`，且不在构建的 src 范围内。
- 安装在系统中的 ROS Noetic TF2 是活动依赖。原工作区随附的 geometry2 源码留在 archive，避免再次覆盖系统 TF2。

## 版本边界

`de28f85` 迁移基线不重写状态机或改动算法参数。除跟踪开关在旧仓库先完成外，该提交仅做路径、同名包名称、
构建与测试入口适配。旧仿真流程和旧控制器单独归类，避免与当前实机主控混淆。

后续搜索方向改动保留两套 yaw 策略，仅增加非固定 yaw 搜索指令的符号配置。
仿真入口使用同一主控代码，额外提供模拟 ToF/IMU 和越过测试平面后才发布的定位。
受控图像模式与 Gazebo 原生相机模式分开记录，不用仿真效果反向修改实机策略。
