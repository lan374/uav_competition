# UAV Competition — ROS Noetic 实机比赛与仿真

本仓库整合原 `sim_ws/src/npurobocourse_sim` 的算法和仿真，以及 `tt_ws/src/rmtt_ros` 的驱动与辅助包。
它本身就是一个 catkin 工作空间。只需在本目录构建，不需要加载旧的两个工作空间。
原目录完整保留。本次是源码归类和路径迁移，不调整地图、飞行参数或算法行为。

当前 yaw 对照分支的控制差异与切换方法见 [起始 yaw 穿环测试](docs/YAW_BRANCH_TESTS.md)。本分支为 A：旋转找环后回正并横移。

已合入 `codex/navigation-handoff`：导航默认采用平面控制，定位/指令中断时暂停并保留目标，恢复后继续；
路线顺序仍为穿环后进入定位毯、到比赛起点、两个内收途经点、终点。配置见 `navigation` 分组。
雷达判定按裁判半径 0.50 米；规划按 0.60 米绕行，按序经过 `(0.40,-1.10)`、`(1.05,-0.40)` 两个内收途经点。只进入膨胀带时向外接回路线，
实际进入雷达区后直飞终点并降落，详见 [任务流程](docs/TWO_STAGE_MISSION.md)。

## 从哪里开始

- **独立裁判节点（本次提供的原版 score.py）**：[docs/REFEREE.md](docs/REFEREE.md)。单独终端运行 `./scripts/start_uav_referee.sh`。

- **只读俯视地图与日志回放**：[docs/MAP_DEBUG.md](docs/MAP_DEBUG.md)。实时入口 `./scripts/open_uav_map.sh`，不改变飞行主控。

- **实机策略与调参配置**：[config/mission.yaml](config/mission.yaml)。这是指向包内配置的相对链接，没有第二份副本。
- **算法流程、方案与示例对应关系**：[docs/TWO_STAGE_MISSION.md](docs/TWO_STAGE_MISSION.md)。
- **当前参数、搜索方向和调参顺序**：[docs/PARAMETERS_AND_TUNING.md](docs/PARAMETERS_AND_TUNING.md)。
- **当前主控的流程仿真及未通过项**：[docs/SIMULATION_FLOW_TESTS.md](docs/SIMULATION_FLOW_TESTS.md)。
- **模块职责与接口**：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。
- **来源映射和迁移改动**：[docs/MIGRATION.md](docs/MIGRATION.md)。
- **验证结果**：[docs/VALIDATION.md](docs/VALIDATION.md)。

实机检测直接沿用原 `rmtt_circle_detection.py`：原图缩放到 360×270，每帧取最大霍夫圆，默认关闭帧间关联。
流程为：1.7 米识别并水平对准，原地降至 1.4 米后持续前进。
圆心上下位置不影响高度；从开始降高起不再根据圆环纠偏，环出画也不打断穿越。
策略、方向、高度、升降响应、圆半径范围、对准条件、穿越、导航到点及终点动作均显式可调。
标定与比赛地图统一使用代码默认值，任务和导航共享。`detection.hough_threshold` 调节检测灵敏度。蓝十字表示机体前向在图像中的投影，
不直接使用窗口中心。修改后在地面重启 PROGRAM。
`gate.use_yaw=false` 时搜索方向由 `visual_servo.search_yaw_direction` 决定。
1.7 米识别、水平对准后降至 1.4 米直穿，就是处理相机下视角的策略。

## 目录

```text
config/                 实机统一参数入口（单文件相对链接）
scripts/                构建、离线测试、实机与仿真入口
tools/                  离线视频回放、仓库检查
src/competition/        rmtt_mission、rmtt_perception、rmtt_navigation
src/driver/             rmtt_driver、rmtt_description、rmtt_teleop
src/localization/       实机 AprilTag 辅助配置；主比赛流程不强制使用
src/simulation/         仿真适配、小车、仿真示例包
src/legacy/             原驱动附带示例/旧控制器，主流程不启动
src/vendor/             Hector、AprilTag 等 ROS 依赖源码
third_party/            PythonRobotics A* 及其原许可证
archive/                历史草稿与重复系统依赖，不参与构建
docs/                   当前说明、迁移记录及原文档归档
```

## 构建与离线检查

基于本机现有 Ubuntu / ROS Noetic / `/usr/bin/python3` 环境。
没有复制旧 build/devel，也没有依靠旧工作区的编译产物。

```bash
cd /home/yl/my_project/uav_competition
./scripts/build.sh             # 实机算法与驱动包；默认 JOBS=2
./scripts/test_offline.sh      # 单元测试、路径检查及静态 launch 解析，不启动节点
./scripts/build.sh all         # 需要仿真/AprilTag/旧示例时，编译全部活动包
```

全量构建包括 Gazebo/Hector C++ 依赖，耗时会更长。系统依赖由 ROS Noetic 环境提供；
可用 `rosdep check --from-paths src --ignore-src` 查看缺失项，不自动安装系统软件。
`rmtt_core.so` 是原驱动提供的 x86-64 二进制，已原样保留；并没有对应可重新编译的核心源码。

## 实机入口（由使用者手动执行）

以下命令是操作说明，整理与离线验证不会执行它们。

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash
roslaunch rmtt_driver rmtt_bringup.launch       # 驱动仍单独启动
./scripts/open_uav_real_console.sh            # 四窗格命令只预填，不自动按回车
# 或仅预览算法：
./scripts/start_uav_real_program.sh --preview
```

PROGRAM 本身不调用任务 start 服务。实机算法仍以 `/image_raw`、`/imu_data`、`/tof_btm`、`/pose` 为输入。
主控仍是驱动控制指令的唯一比赛算法出口；归档或旧示例控制器不会由实机入口自动启动。
进入 `traverse` 后，首条有效的新 `/pose` 即接管到比赛起点的导航；进入前缓存不触发接管，
无定位时仍受原有前进时间预算和等待超时保护。策略与条件详见 [两阶段流程](docs/TWO_STAGE_MISSION.md)。

## 仿真入口

当前两阶段主控使用独立的流程回归入口：

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash
/usr/bin/python3 tools/run_flow_sim.py --case fixed --vision fixture --output /tmp/uav-flow-fixed
# 将 --case 改为 cw / ccw，分别检查非固定 yaw 的两个搜索方向。
# --vision gazebo 使用 Gazebo 原生渲染图像；失败时退出码为 1，见仿真报告。
```

每次使用新的输出目录。测试器创建私有本地 ROS/Gazebo master，加载当前 `competition_node.py`
和导航器，结束后关闭自己的进程；不启动实机驱动。fixture 模式使用受控图像、短路线及无碰撞的虚拟环，
只检查状态流转；它通过不代表原生渲染、真实识别或实飞通过。所有仿真覆盖值记录在输出目录，实机 YAML 不改写。

完成 `./scripts/build.sh all` 后，仿真场景入口为 `scripts/start_sim.sh`，算法控制台为
`scripts/open_uav_console.sh`。这两个是保留的旧仿真流程入口，不能用其结果证明当前两阶段主控已通过。
旧仿真参数仍放在各比赛包的 `config/*_sim.yaml`，不与实机 YAML 混用。
原同名仿真示例包已改为 `rmtt_sim_tracker` 和 `rmtt_sim_apriltag`，具体命令映射见迁移记录。
本次未改变场景坐标，也未解决比赛规则与本地裁判的地图差异。

## Git 与来源

新仓库独立保存版本。基线 `7252e67` 已推送到 `lan374/uav_competition` 的 `main`；
首条定位接管逻辑及对应测试、文档在该基线之后以独立提交保存。
迁移前的算法提交为 `096b2b7`（跟踪开关），
驱动基于 `032685a`，其未提交修改也已按磁盘现状复制。
[来源清单](docs/MIGRATION_SOURCES.json) 记录每个迁入文件的源路径与原始 SHA-256；
路径适配的逐文件差异记录在 [docs/MIGRATION_CHANGES.json](docs/MIGRATION_CHANGES.json)。
各第三方源码保留原版权声明及已有许可证；原工程没有统一、完整的许可证，未替其重新指定许可证。
