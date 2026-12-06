# UAV Competition

基于 ROS Noetic 的 RoboMaster Tello Talent 无人机项目，包含实机比赛流程、Gazebo 仿真、空地协同及教学示例。

## 功能

- 圆环检测、水平对准、降高穿越。
- 定位毯导航、途经点规划、雷达区域绕行及终点降落。
- Gazebo 无人机仿真与任务流程回归。
- 真实无人机与仿真小车协同跟随。
- 独立裁判计时、可选分数显示及俯视地图。
- 人脸、二维码、AprilTag、手势控制和 TF 示例。

## 环境与构建

使用 Ubuntu、ROS Noetic、Python 3；仿真需要 Gazebo。
本仓库是独立 catkin 工作空间，不需要加载旧工作空间。
在已加载 ROS Noetic 环境的终端，进入仓库根目录：

```bash
./scripts/build.sh          # 实机算法与驱动
./scripts/build.sh all      # 包括仿真和教学示例
source devel_isolated/setup.bash
```

原驱动核心为随仓库提供的 x86-64 二进制，使用时需要兼容的运行环境。

## 快速使用

以下命令均从仓库根目录执行。每个终端先加载 ROS 环境和本仓库的 `devel_isolated/setup.bash`。

### 实机

```bash
roslaunch rmtt_driver rmtt_bringup.launch
```

另开终端：

```bash
./scripts/open_uav_real_console.sh
```

控制台提供程序和状态查看入口，任务由使用者手动开始。
实机参数统一在 [config/mission.yaml](config/mission.yaml)，修改后落地重启程序生效。

### 仿真

```bash
./scripts/start_sim.sh
```

另开终端启动原仿真任务：

```bash
./scripts/start_uav_program.sh
```

当前比赛主控另有流程回归工具，见 [仿真说明](docs/SIMULATION_FLOW_TESTS.md)。

### 空地协同

实机驱动就绪后，另开终端：

```bash
roslaunch rmtt_air_ground air_ground.launch
```

如果 ROS master 重启，需要重新启动空地协同。更多说明见 [空地协同](src/competition/rmtt_air_ground/README.md)。

### 裁判与地图

```bash
./scripts/start_uav_referee.sh
./scripts/open_uav_map.sh
```

分别在独立终端运行。裁判使用提供版本的 `score.py`，独立于飞行任务。

## 文档

- [功能与入口索引](docs/FEATURES.md)：实机、仿真和其他示例。
- [任务流程](docs/TWO_STAGE_MISSION.md) · [参数说明](docs/PARAMETERS_AND_TUNING.md)
- [地图使用](docs/MAP_DEBUG.md) · [裁判使用](docs/REFEREE.md)
- [模块架构](docs/ARCHITECTURE.md) · [历史开发记录](docs/history/README.md)

## 目录

```text
config/              实机配置入口
scripts/             构建、启动与检查脚本
tools/               视频回放、仿真回归与仓库检查
src/competition/     任务、感知、导航、裁判与空地协同
src/driver/          实机驱动、模型与遥控
src/localization/    实机定位辅助
src/simulation/      仿真适配、小车与示例
src/legacy/          保留的原始教学和控制示例
src/vendor/          ROS 依赖源码
third_party/         第三方算法及许可证
docs/                使用说明与历史记录
archive/             已归档资料
```

`legacy` 表示原始实现来源，不表示相关功能已删除。第三方代码保留原许可证和来源信息。
