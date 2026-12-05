本分支为 A 版，默认 `gate.use_yaw=true`。起始 yaw 策略与两个新增平移搜索参数见 [对照测试](YAW_BRANCH_TESTS.md)。

# 实机策略与现场调参

配置入口：`config/mission.yaml`。参数按实际调试动作分组，落地后重启 PROGRAM 生效。
保留影响动作选择、方向、速度、响应和阶段切换的现场参数，不按参数数量硬裁减。
每项当前值与中文说明直接写在 YAML 中。

| 调试内容 | 显式参数 |
|---|---|
| 搜索/穿环高度与驱动方向 | `flight.search_height_m`、`fixed_height_m`、`driver_forward_sign`、`takeoff_wait_s` |
| 升高及降高到位 | `takeoff.height_tolerance_m`、`stable_time_s`、`stable_height_span_m`、`vertical_command_limit` |
| 固定航向策略 | `gate.use_yaw`、`fixed_yaw_rad` |
| 搜索方向和旋转速度 | `visual_servo.search_yaw_direction`、`search_yaw_command` |
| 帧间跟踪开关 | `detection.enable_tracking`：开启时按上一帧圆心和半径延续目标，关闭时每帧独立选最大圆 |
| 圆形检测灵敏度与尺寸范围 | `detection.hough_threshold`、`min_radius_px`、`max_radius_px` |
| 水平对准条件 | `visual_servo.bearing_tolerance_rad`、`alignment_settle_s` |
| 横移速度与响应 | `visual_servo.lateral_gain`、`max_lateral_command` |
| 航向纠偏响应与到位条件 | `visual_servo.yaw_gain`、`yaw_tolerance_rad` |
| 原地降高速度 | `crossing.descent_command`，固定下降幅值，默认 0.12 |
| 穿越高度容差及速度 | `crossing.height_tolerance_m`、`forward_command` |
| 到终点后的动作 | `carpet_navigation.land_at_finish` |
| 导航贴合程度与响应 | `navigation.controller.lookahead_m`、`proportional_gain.horizontal` |
| 全流程速度限幅 | `navigation.controller.command_limit` 下的 `linear_xy`、`linear_z`、`angular_z` |
| 导航平面策略 | `navigation.controller.planar=true`：升降零指令，到点不要求高度/yaw |
| 定位/指令暂停条件 | `navigation.safety.pose_timeout_s=0.8`、`command_timeout_s=0.8`；恢复后继续 |
| 导航到点条件 | `navigation.controller.arrival_tolerance.horizontal_position_m=0.15`、`settle_time_s=0.20` |

默认 `enable_tracking=false`，沿用原示例每帧选最大圆；设 true 才启用帧间关联。
两种模式都使用当前图像的霍夫圆结果；漏检时不生成预测测量。
开启后短暂漏检保留目标记忆，超过现有 1.2 秒记忆时间后重新选最大圆。
此开关影响识别和水平对准，不影响原地降高或穿越控制，也不增加身份确认门槛。

## 调参中的实际关系

- `use_yaw=false`：按选择方向旋转搜索，识别后停止搜索旋转并横移对中。
  `true`：保持相对起始机头的预设航向并横移对中。
- 当前检测直接采用原示例：原图缩放为 360×270，灰度、中值滤波 5，霍夫 `param1=50`、`param2=50`，默认半径 60～120 像素。
  检测前不做图像去畸变；选圆后仅对圆心做坐标转换供水平控制。
- 圆半径范围以内部宽 360 像素的图像为准，不是原始 960×720 图像。
  最小半径可排除小目标，最大半径可排除过大的误检；霍夫阈值不是概率分数。
- 横移速度同时受 `max_lateral_command` 和水平总限幅 `linear_xy` 约束。
  前进指令也受该总限幅约束；速度指令值不是米/秒。
- 升高使用固定指令 `takeoff.vertical_command_limit=0.20`，进入搜索高度允许范围后清零并观察稳定性。
  不再使用高度比例增益，搜索和对准阶段升降指令为零。
- 原地下降使用 `-crossing.descent_command=-0.12`，到 1.4+0.08 米以下即清零，再开始前进。
  穿越及等待定位时升降指令始终为零，不再主动回升；下降幅值仍受 `linear_z` 限幅。
- 前进方向为 `driver_forward_sign=1`，与原示例正 x 前进一致。
- 航向响应、搜索旋转速度最终都受 `angular_z` 限幅。
- 导航到点条件只用于比赛起点和终点，中间路径点不停车确认。

搜索高度允许误差为 ±0.15 米；在该范围内连续观察 0.5 秒，高度变化范围不超过 0.05 米后，
开始水平搜索/对准。例如目标 1.7 米、ToF 稳定在 1.6 米也可继续。
穿越前原地降到 1.4 米的容差由 `crossing.height_tolerance_m=0.08` 单独控制。
升高日志记录目标、ToF、误差、稳定窗口变化范围和上下指令。

## 确定的流程

1. 起飞等待和升高期间显示原图，不检测圆、不建立跟踪；高度稳定后清空旧目标，开始 1.7 米搜索、识别和水平对准。图像上下偏差不改变高度。
2. 水平对准后原地降到 1.4 米，从开始降高起停止使用圆环反馈。
3. 保持高度和已对准航向持续前进，仅在收到前进开始后产生的有效新 `/pose` 时停止直穿并进入第二阶段；没有定位就继续前进，不再使用穿越时长参数。
4. 新定位若在毯外，先沿避开雷达区的进入段飞入地图；进入时升降指令为零，沿用导航水平增益与速度上限。随后到比赛起点，再按现有 A* 路径绕开雷达区到终点。

双高度流程就是处理相机下视角的策略，不把测量下视角作为额外条件。

相机标定、比赛固定地图、控制循环和数据通信细节继续使用默认值。
旧的圆度试探、身份锁定和盲飞预算字段不放回现场配置。
`score.py` 保持原样，算法适配用户提供的裁判数据。

详细方案、示例对应关系和启动方式见 [两阶段任务](TWO_STAGE_MISSION.md)。

水平对准恢复此前已能穿环的条件：`bearing_tolerance_rad=0.03`（约 1.7°），`alignment_settle_s=0.35` 秒；原示例检测方法、降高后不再看环的策略不变。穿环高度保留当前现场配置 1.4 米。

## 导航衔接分支

当前 `codex/navigation-handoff` 从主分支建立，未合并 A/B 的 yaw 搜索实验。
参考示例，导航只做平面控制并保持接管航向，输出零升降指令；0.15 米到点容差小于裁判的 0.35 米。
不再要求高度、yaw 同时达到精度，也不设置导航总时长后取消任务的门槛。
无新定位时不进入第二阶段；新定位到达即结束直穿，即使需要等规划也不会恢复盲目前进。
路径/定位接收顺序、短暂断流或单次规划失败均只暂停并保留目标，不自动降落。
规划使用 0.60 米膨胀半径，判定是否进入雷达区使用地图原始半径 0.50 米（严格小于，和裁判一致）。
原始圈外但膨胀带内会向外接回路线；实际进入雷达区则固定切换为直飞终点、到点降落。
直飞回退不受 `land_at_finish=false`（显式测试配置） 影响；复用现有速度、水平到点容差和确认时间，不新增调参项。
`planar=false` 保留旧三维路径控制兼容性；默认启用的平面模式无需高度或 yaw 到点阈值。

正常任务默认 `carpet_navigation.land_at_finish=true`，到终点后执行降落；需要悬停测试时才改为 false。

雷达额外绕行余量为 `navigation.planner.radar_clearance_m=0.0` 米，
有效规划半径=裁判0.50+机体0.10=0.60米。
此参数只影响雷达绕行；A*栅格、路径简化、跟踪捷径、膨胀带恢复和俯视地图共用此值，
不扩大地图边界的机体余量，也不改变裁判判定。
本轮保留现场已有调参：高度稳定波动0.10米、霍夫阈值40、水平对准容差0.05弧度、
前进请求0.7（仍受水平总上限0.15限制）、导航到点容差0.30米。

当前使用 `carpet_navigation.via_points_xy_m: [[0.40,-1.10],[1.05,-0.40]]`，替代单个角落转弯点。
任务依次到起点、途经点1、途经点2、终点，每段单独规划；途经点用现有前视距离0.15米作到达范围，
终点保留现场0.30米容差。保持人工已调的搜索1.8米、穿越1.55米，其余现场值保留。
裁判恢复tt_ws的原版终端计时输出，仍使用本次指定的新裁判文件；不默认启用辅助分数终端。

导航速度单独由 `navigation.controller.command_limit.navigation_linear_xy=0.25` 控制，
搜索/对准/穿环仍使用 `linear_xy=0.15`。两个值是驱动指令上限，不是标定后的米/秒。
任务出口与导航器使用同一导航上限；地图进入、余量恢复和触雷返航同属导航阶段。
途经点/终点附近仍按现有水平增益和距离减速，到点范围、确认时间、路径均不变。
