2025-05-29：支持仿真测试和[虚实结合测试](https://github.com/npu-ius-lab/npurobocourse_sim/tree/sim2real)。

2024-06-16：无人机位姿话题重映射为 /pose。

# 智能无人系统综合设计仿真环境

![sim.jpg](sim.jpg)

西北工业大学[智能无人系统综合设计](https://github.com/cavayangtao/npurobocourse)课程仿真环境。

仿真建立在开源项目[hector_quadrotor](https://github.com/RAFALAMAO/hector-quadrotor-noetic)和[tianbot_mini](https://github.com/tianbot/tianbot_mini)基础上。

测试环境：Ubuntu 20.04/ROS Noetic。

## Usage

编译：

```
catkin_make_isolated
```

### 仿真环境

启动Gazebo仿真环境，一个无人机，一个小车：

```
roslaunch hector_quadrotor_demo sim.launch
```

无人机穿越圆环，并飞行至指定航点：

```
roslaunch rmtt_tracker rmtt_smach_to_pass.launch
```

小车gmapping建图：

```
roslaunch tianbot_mini slam.launch
```

小车amcl定位导航：

```
roslaunch tianbot_mini amcl.launch
```

小车跟随无人机（无避障）：

```
rosrun hector_quadrotor_demo turtle_tf2_listener.py
```

小车跟随无人机（避障）：

```
roslaunch tianbot_mini amcl.launch
rosrun rmtt_tracker pub_goal.py
```

无人机跟踪小车二维码：

```
##启动无人机键盘遥控节点，使相机对准二维码
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
##打开新终端
roslaunch rmtt_apriltag detection.launch
##打开新终端
roslaunch rmtt_tracker rmtt_tag_tracker.launch
```

### 实机两阶段比赛入口

实机流程：图像反馈穿环 → 定位毯上导航。仿真入口保持旧流程。
**只修改 `rmtt_mission/config/mission.yaml`**：飞行、环尺寸、视觉、导航、相机标定全部在这里。
实机不再读取 `rmtt_perception/config/perception.yaml` 或 `rmtt_navigation/config/controller.yaml`。

在工作空间根目录编译并打开控制台：

```bash
source /opt/ros/noetic/setup.bash
catkin_make_isolated --pkg rmtt_navigation rmtt_mission
./src/npurobocourse_sim/open_uav_real_console.sh
```

实机驱动仍需另开终端单独启动：

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash  # 从当前仓库根目录执行
roslaunch rmtt_driver rmtt_bringup.launch
```

控制台命令只预填，手动执行 PROGRAM、监视器，最后执行 START MISSION。
程序默认从同级 `tt_ws` 加载驱动环境、从当前 `sim_ws` 加载算法环境。
`--config 路径` 可指定另一份完整参数文件；`--workspace` 可更换实机工作空间。

`flight.fixed_height_m` 是唯一的目标高度。驱动起飞等待后，ToF 定高到目标 ±0.12 m，
短窗口滤波且稳定 0.3 s 就开始图像搜索（固定 yaw 模式保持航向）；30 s 内未达到会报告当前/目标高度并请求降落。
第一阶段总时限为 240 s。状态窗格显示实时 ToF 高度。

`gate.use_yaw: false` 使用图像圆度找正；true 使用固定 yaw 辅助。
固定 yaw 以任务 start 时机头方向为零，左转为正。
第一阶段只用圆心水平角误差、图像圆度（纯视觉方案）或固定 yaw（固定方案）对正。
图像上下偏差不作为穿越条件；起飞后完成定高，随后高度由独立 ToF 控制维持。
图像订阅只缓存最新帧，耗时识别由独立定时器处理，避免订阅线程积压图像。
识别只找灰度圆/椭圆，优先可见内轮廓，允许外框裁切和局部遮挡，不要求内外环配对或亮度关系。
锁定后在每张新图像的局部边缘上重拟合，短时漏检保留目标编号，不用预测位置冒充测量。
`detection.enable_tracking` 默认 true；设 false 可对比每帧独立全图检测，修改后地面重启 PROGRAM。
固定航向下粗对准即可低速闭环接近，穿越时持续横移纠偏、随角误差调节前进。
水平居中容差约 0.86°、固定航向容差约 1.7°；停止横移后采集的至少 3 张新图像确认稳定 0.35 秒，才允许有限无视觉前进。
前进指令最高 0.14，累计前进上限 12 秒、累计无视觉前进上限 3 秒、首次前进后总时长上限 15 秒；均为试调值，不代表已验证距离。
定位毯 `/pose` 在前进时并行确认，稳定后提前交接；导航中间航点连续通过，仅起点/终点停留确认。
不估计深度，不等待提交距离，不要求速度标定。固定下倾角目前未知，在唯一配置中保留待填写入口。

预览模式不输出驱动指令，并拒绝 start 服务：

```bash
./src/npurobocourse_sim/start_uav_real_program.sh --preview
```

服务为 `/gate_mission/mission/start`、`/abort`、`/land_now`（后两者同样带 `/gate_mission/mission` 前缀）。
完整操作与参数说明见 [两阶段说明](../TWO_STAGE_MISSION.md)。

### 虚实结合

仿真无人机位姿同步显示为实物无人机在定位毯上的位姿：

```
roslaunch hector_quadrotor_demo sim_real.launch
```
 
## 调节无人机相机朝向

如果无人机相机需要改成垂直向下，修改npu_simulator/hector-quadrotor-noetic/hector_quadrotor/hector_quadrotor_description/urdf/quadrotor_hokuyo_utm30lx.urdf.xacro第22行，将相机角度改成：

```
<origin xyz="0.05 -0.0 -0.25" rpy="0 ${M_PI*90/180} 0"/>
```

## 引用

    @ARTICLE{yt23jygc,
        author={杨韬, 常晓飞, 张通, 付斌, 符文星},
        journal={教育观察}, 
        title={面向“人工智能+无人系统”的课程建设——以智能无人系统综合设计课程为例}, 
        year={2023},
        volume={12},
        number={22},
        pages={56-60}}

## Copyright

原说明引用 `LICENSE.txt`，迁入资料中未提供该文件。各第三方组件以其随附许可证为准。
