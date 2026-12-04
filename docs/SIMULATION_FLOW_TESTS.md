# 两阶段穿环流程验证（2026-12-04）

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
