# 两阶段穿环流程验证（2026-12-04）

## 首条穿越后定位接管

基于已提交并推送的 `7252e674bc630b92b17c7c3f26c0937603a5178f`，本节记录该基线之后的接管修改。
执行 `scripts/test_offline.sh` 后，122 项测试通过；51 个包的仓库检查、实机与仿真 launch 静态解析通过。
保留原有 Hector Xacro 的 pi 重定义警告。

新增或更新的离线覆盖包括：固定/非固定 yaw 都由单条有效新定位下发真实路线；接近阶段定位不接管；
进入穿越清除缓存；采集时间不得早于或等于实际进入时刻；零/过期/未来时间戳、错误坐标系、
非有限位置和非法四元数被拒绝；有效定位不再等待帧数或相邻跳变比较；
无定位时三个前进预算分别停止运动、等待超时请求降落；原地图安全检查继续生效。

最终代码运行固定 yaw、受控图像的隔离 Gazebo 流程，通过 `competition_flow_sim.launch` 包含用户 PROGRAM
实际使用的 `gate_mission_real.launch`，加载当前任务和导航节点。没有运行实机启动脚本或实机驱动。

| 事件 | 仿真时间（秒） |
|---|---:|
| 进入 `RING/traverse` | 9.312 |
| 首条定位采集时间 | 14.178 |
| 进入 `CARPET/to_start` | 14.212 |
| 进入 `CARPET/to_goal` | 15.612 |
| 进入 `COMPLETE/hold` | 20.162 |

首条定位到接管相差 0.034 秒，状态字段 `stable_pose_frames=1`，没有多帧确认或固定时长等待。
首条定位的 x 为 0.650870 m，符合测试器仅在 x≥0.65 m 发布定位的设定。
最终结果和事件日志位于 `/tmp/uav-pose-handoff/sim-fixed-final/`；离线输出为
`/tmp/uav-pose-handoff/offline-tests.log`。复现方式：

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash
/usr/bin/python3 tools/run_flow_sim.py --case fixed --vision fixture --output /tmp/uav-first-pose-new-run
```

输出目录必须为新的或空目录。测试器确认运行前后实机配置字节一致；另与基线比较 YAML 解析值完全一致，
本次仅改配置中文注释。此轮没有改识别、yaw 策略、前进参数、地图参数或仿真覆盖项。
受控图像、短路线及无碰撞虚拟环仅用于流程验证；未重跑本轮修改后的原生相机与两个旋转方向仿真，
也未进行实机验证。下列基线失败记录仍然有效，不能将本节通过解释为原生视觉或实飞已通过。

## 基线 `7252e67` 的既有验证

Ubuntu 20.04、ROS Noetic，本机工作树。运行 `bash scripts/test_offline.sh` 后，111 项测试通过，51 个包的仓库检查及实机、仿真 launch 静态解析通过。Hector Xacro 的 pi 重定义警告仍存在。

| 图像输入 | 航向策略 | 观测结果 |
|---|---|---|
| 受控图像 | 固定航向 | 经 align_fixed_yaw、traverse、地毯起点与终点，进入 COMPLETE/hold |
| 受控图像 | 顺时针搜索 | 经 align_roundness 完成全流程。53 个搜索命令样本均为零水平平移、负偏航 |
| 受控图像 | 逆时针搜索 | 经 align_roundness 完成全流程。53 个搜索命令样本均为零水平平移、正偏航 |
| Gazebo 原生相机 | 固定航向 | 检出圆环并进入 traverse。随后失去穿越视觉反馈，停止前进。等待稳定地毯定位超时后进入 LAND/descend，未完成 |

受控图像场景中的虚拟环无碰撞，模拟定位在机体越过 x=0.65 m 后发布。三组首次定位位置分别为 0.6519、0.6503、0.6517 m。受控图像未模拟距离引起的视尺寸变化。原生场景包含有碰撞的圆环，本次没有收到地毯定位。日志不足以判定视觉反馈中断的物理原因。原生相机的两个旋转方向未在本轮测试。

## 复现与证据

在项目根目录加载环境，每次运行使用新的空输出目录。

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash
out=$(mktemp -d)
for mode in fixed cw ccw; do
  /usr/bin/python3 tools/run_flow_sim.py --case "$mode" --vision fixture --output "$out/$mode"
done
/usr/bin/python3 tools/run_flow_sim.py --case fixed --vision gazebo --output "$out/native-fixed"
```

每次运行使用独立的本地 ROS/Gazebo master。`result.json` 记录终态、搜索命令及配置校验，`events.jsonl` 记录状态切换，`config_differences.json` 记录仿真覆盖项。本轮输出位于本机临时目录 `/tmp/yl-gate-validation.5IkVsv`。四次测试均确认实机主配置字节一致。策略选择、参数单位和实机调参说明见[参数指南](PARAMETERS_AND_TUNING.md)。这些仿真结果仅用于流程回归。
