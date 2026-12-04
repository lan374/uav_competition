# 当前参数与后续调参指南

唯一实机算法配置：仓库根目录 `config/mission.yaml`，它链接到比赛包内的同一个文件。
旧 `mission_sim.yaml`、`perception_sim.yaml` 和 `controller_sim.yaml` 属于旧仿真流程，实机不加载它们。
参数在节点启动时读取；地面停止并重新启动 PROGRAM 才会生效，不支持运行中自动重载。

## 两个独立开关

```yaml
gate:
  use_yaw: true
  fixed_yaw_rad: 0.0
visual_servo:
  search_yaw_direction: ccw
  search_yaw_command: 0.3
detection:
  enable_tracking: true
```

`use_yaw=true`：固定预设航向并横移对中，忽略搜索方向与圆度对正门槛。
`use_yaw=false`：起飞定高后原地旋转扫描，随后偏航居中、横移比较圆度找正。
从上往下看，`cw` 为顺时针右转、`ccw` 为逆时针左转；搜索幅值始终填正数。
锁定后纠偏转向取决于图像误差；搜索方向不会反转正常纠偏。
跟踪开关独立于这两种策略。关闭跟踪仍检查图像时效、重复帧与控制观测突变。

非固定 yaw 的当前实现边界：进入 traverse 后保持记录航向，`VisualServo.step()` 返回的图像偏航指令
没有用于该阶段的最终偏航输出。若此时圆心再次偏离，不能期待程序仍按前一阶段方式自动转头追中；
它可能减速或停止。这一项已记录，未因仿真表现直接修改策略。

## 单位、优先级与边界

- 长度用米，时间用秒，大多数角度用弧度；安装角 `mount_pitch_down_deg` 明确用度。
- `/cmd_vel` 在实机驱动中的值不是已标定的 m/s；仿真 Hector 接口的物理单位不能直接拿来调实机速度。
- 参数先读取 `configuration.py` 默认值，再由同名 YAML 项覆盖；导航还有自己的默认参数合并。
  高级默认参数可以补到同一个 `mission.yaml`，不需要另开一份配置。
- `fixed_yaw_rad` 相对本次 start 的机头方向，0 不是地图绝对零航向。
- `duration_s` 统计发送正向指令的累计时间，包括低速接近；暂停不计入，但仍占用总时长上限。
- `max_blind_duration_s` 累计无视觉前进时间，重新看到圆不清零；时间预算不能解释为距离或穿越成功。
- 前进与横移受 `navigation.controller.command_limit.linear_xy` 总向量限幅。
  搜索旋转幅值不得超过 `angular_z`；视觉纠偏还有默认 `max_yaw_command=0.25`。

## 当前关键参数及修改方向

| 参数 | 当前值 | 意义及调节影响 |
|---|---:|---|
| `flight.fixed_height_m` | 1.7 | 目标/环心高度；按实测修改，不根据画面上下偏差追环 |
| `takeoff.height_tolerance_m` / `stable_time_s` | 0.12 / 0.30 | 定高误差与稳定时间；过紧可能拖慢起飞阶段 |
| `takeoff.vertical_command_limit` | 0.20 | 爬升指令上限；其他正常定高使用上下限幅 0.12 |
| `detection.coarse_image_width_px` | 640 | 处理尺寸；提高后小边缘更清楚，同时增加耗时 |
| `detection.min_minor_axis_px` | 32 | 处理图内最小短轴/轮廓跨度；减小会保留远处目标，也会增加背景小轮廓 |
| `detection.canny_low` / `canny_high` | 20 / 60 | 边缘阈值；降低保留弱边缘，同时增加噪声 |
| `detection.max_normalized_fit_error` | 0.06 | 有效支持点的归一化径向误差上限；放宽可能接纳畸形轮廓 |
| `visual_servo.bearing_tolerance_rad` | 0.015 | 水平角容差约 0.86°，进入后横移指令归零 |
| `visual_servo.yaw_tolerance_rad` | 0.03 | 固定航向误差容差约 1.7° |
| `visual_servo.roundness_threshold` | 0.92 | 仅非固定 yaw 对正分支使用；短轴/长轴 |
| `visual_servo.lateral_gain` / `lateral_damping` | 0.8 / 0.18 | 横移比例与变化率阻尼；过大可能振荡，阻尼过强可能反应迟缓 |
| `visual_servo.max_lateral_command` | 0.10 | 横移指令限幅 |
| `visual_servo.yaw_gain` / `yaw_integral_gain` | 1.0 / 0.15 | 航向/居中反馈；积分帮助消除持续小误差，过强可能反向后迟滞 |
| `visual_servo.target_lock_frames` | 2 | 启动反馈前的有效新图像数 |
| `visual_servo.aligned_frames` / `alignment_settle_s` | 3 / 0.35 | 严格对正确认；只统计停止横移后采集的新图像，两个条件都要满足 |
| `visual_servo.approach_bearing_rad` / `approach_yaw_rad` | 0.06 / 0.10 | 前进调速范围，达到边界时停止前进；不是距离门槛 |
| `visual_servo.image_timeout_s` | 0.8 | 图像采集到控制的最大年龄；包含传输与处理，不能用处理时刻替代采集时刻 |
| `visual_servo.detection_grace_s` | 1.2 | 感知身份记忆及控制短时漏检宽限；仍需当前真实边缘才能输出测量 |
| `visual_servo.target_loss_timeout_s` | 3.0 | 已锁定后的丢环时限；未提交穿越超时请求降落，穿越中停止前进等待定位 |
| `crossing.forward_command` | 0.14 | 闭环穿越最大前进指令；固定 yaw 接近阶段最高使用其一半 |
| `crossing.duration_s` / `max_duration_s` | 12 / 15 | 累计正向指令时间／首次前进后的总时间上限 |
| `crossing.max_blind_duration_s` | 3 | 累计无视觉前进上限，仍需最近已对正确认许可 |
| `carpet_navigation.localization_timeout_s` | 20 | 保护停止后等待首条有效的穿越后新定位的时限 |
| `navigation.controller.lookahead_m` | 0.15 | 连续路径跟踪前视距离；增大可能提前转弯，仍要通过线段碰撞检查 |
| `navigation.controller.arrival_tolerance.*` | 0.10 m / 0.12 m / 0.10 rad / 0.20 s | 起终点水平、高度、航向及到达确认时间 |
| `carpet_navigation.land_at_finish` | false | 到终点后悬停；true 才请求降落 |

## YAML 未展开的常用默认值

以下不是另一个配置入口。需要改变时，将对应项补到主 YAML，附中文注释。

| 参数 | 生效默认值 | 用途 |
|---|---:|---|
| `visual_servo.control_rate_hz` / `detection_rate_hz` | 20 / 8 | 控制与识别频率；增加识别频率不保证实际处理能跟上 |
| `visual_servo.imu_timeout_s` / `image_imu_slop_s` | 0.4 / 0.15 | IMU 时效／图像与 IMU 采集时刻允许差值 |
| `visual_servo.max_tilt_rad` | 0.25 | 机体横滚或俯仰超过此值拒绝正常图像反馈，约 14.3° |
| `validation.tof_timeout_s` | 0.5 | ToF 时效 |
| `validation.pose_timeout_s` / `navigation_timeout_s` | 0.4 / 0.4 | 定位／导航心跳与指令时效 |
| `carpet_navigation.localization_frames` / `max_pose_jump_m` | 8 / 0.15 | 仅保留兼容默认值，当前首条定位接管不使用这两项 |
| `detection.min_axis_ratio` | 0.2 | 最小短长轴比，拒绝极扁的拟合 |
| `detection.min_contour_fraction` | 0.55 | 局部拟合弧线支持度；全图仍有额外 0.65 门槛 |
| `visual_servo.probe_command` | 0.06 | 非固定 yaw 的横移试探指令 |
| `visual_servo.probe_duration_s` / `min_probe_duration_s` / `max_probe_duration_s` | 0.4 / 0.1 / 0.8 | 非固定 yaw 试探时长与自适应范围 |
| `visual_servo.sample_frames` / `settle_s` / `roundness_improvement` | 4 / 0.5 / 0.002 | 试探圆度采样、稳定时间及可分辨改善量 |
| `visual_servo.max_probe_time_s` | 20 | 非固定 yaw 累计横移试探时限 |
| `navigation.safety.max_path_deviation_m` | 0.04 | 原路径偏离参考，当前可恢复时先纠偏或重规划，不直接因轻微偏离中止 |

主控的 `validation.pose_timeout_s` 与导航器的 `navigation.safety.pose_timeout_s` 当前都为 0.4 秒，
是两处独立检查；若后续修改定位时效，需同时核对这两项，不能只改主控就认为导航同步放宽。

### 首条定位接管的参数边界

进入 `traverse` 时清空此前定位缓存；收到采集时间严格晚于进入时刻的首条有效 `/pose`，
下一次控制检查即下发到比赛起点的路线，不再等待多帧、相邻位置跳变确认、固定距离或固定前进时长。
`localization_frames` 和 `max_pose_jump_m` 不再控制接管快慢，不应通过修改这两项调节接管。
保留坐标系、有限数值、四元数、时间戳及原有地图可通行检查；有效定位收到后仍以 20 Hz 控制周期处理。

12 秒累计前进、3 秒累计无视觉前进、15 秒总前进时间仍为无定位时的保护预算，非正常接管门槛。
预算耗尽后停止前进，等待定位最多 `localization_timeout_s`；若从未进入 `traverse`，定位也不会跳过穿越状态。
本次实机参数值全部保持原样，只修改了相关中文注释和接管逻辑。

## 代码中的筛选常量

这些目前不能通过随意新增 YAML 键修改。改变它们属于算法修改，应单独提交并用真实图像回放验证：

- `image_ring.py`：轮廓至少 20 点；法向与边缘梯度一致度 >0.95；周向 36 分段，每段至少 2 个支持点；
  全图候选支持度 ≥0.65；支持度不足 0.85 时允许 Hough 补充；最多处理 24 条大轮廓。
- `image_ring.py`：重搜的位置/尺寸联合差异 <0.35；多条中心接近的可信轮廓优先选较小轮廓。
- `visual_servo.py`：水平角突变 >0.25 rad 或直径比例不在 (0.7, 1.4) 内时中断观测；
  改变这些判断会影响错误目标切换防护。
- 默认项 `detection.max_candidate_count` 目前未被这条图像检测路径使用，修改它不能替代上述数量限制。

## 推荐调参顺序

1. **记录基线。** 记录 Git 提交、主配置副本、策略开关、机载原始视频、Vision/Planar alignment/任务状态日志。
   每轮只改一组有明确目的的参数，不把仿真值复制进实机配置。
2. **确认图像与外参。** 核实 960×720 图像及已有内参；测量相机固定下倾角。
   当前 0° 是保留值，不表示水平。若旋转矩阵已包含下倾，不能再重复填写安装角。
3. **先验证静态识别。** 地面预览或离线回放不同距离、角度、外框裁切、标记遮挡画面。
   先看是否选中内圆，记录漏检原因和拟合中心，随后才决定小轮廓阈值、Canny 或形状筛选是否需要改。
4. **比较跟踪开关。** 使用同一段机载视频分别运行 true/false，比较有效帧率、中心跳变、目标编号、
   局部跟踪/全图重搜次数和耗时。不要把预测位置当作真实识别成功。
5. **验证符号与基本反馈。** 在用户控制的地面/低风险试验中确认图像左右、偏航正负和搜索方向。
   固定 yaw 依赖赛前机头大致朝向环面；非固定 yaw 观察圆度试探是否能形成一致趋势。
6. **再处理横移与航向响应。** 若来回摆动，先看输入是否跳变、图像是否滞后，再研究比例/阻尼；
   若长期小航向残差，检查 IMU 与控制方向后评估积分。不先通过放宽对正容差隐藏问题。
7. **最后验证接近与穿越。** 在识别、定高、横移已稳定的条件下测量实机位移与耗时，
   再调整前进幅值和时间预算。三个预算分别记录；12 秒不能作为 2.5 米的既定换算。
8. **导航独立核对。** 地图坐标、障碍区、机体半径、起终点按比赛实测更新，随后验证定位接管和路径。
   不根据当前简化仿真地图推断真实障碍物位置。

| 现象 | 先检查 | 可能涉及的项 |
|---|---|---|
| 能看到内圆但识别断断续续 | 边缘完整性、支持度、模糊、局部遮挡、处理耗时 | 小轮廓阈值、Canny、形状支持度；不要只延长漏检宽限 |
| 圆框从内圈跳到外圈或背景 | 编号变化、轮廓选择、中心/尺寸关联 | 跟踪开关与关联实现；标记辅助尚未实现 |
| 搜索方向与期望相反 | 是否 use_yaw=false、俯视方向定义、驱动正负号 | search_yaw_direction；保持 search_yaw_command 为正 |
| 对正确认一直累计不上 | 停车后是否有足够新帧、采集年龄、横移/航向是否持续超差 | aligned_frames、alignment_settle_s、两项角度容差及实际响应 |
| 接近时越来越慢 | 水平/航向误差、角变化率、限幅和图像延迟 | approach_*、比例/阻尼；不把时间加长当作所有问题的解决办法 |
| 圆离开画面就停在环前 | 最近对正许可、累计无视觉时间、目标身份是否改变 | 实际画面与运动记录；仿真失败不能直接证明实机应放宽预算 |
| 已进入定位毯却不接管 | 是否曾进入 traverse、定位采集时间是否晚于进入时刻、frame_id、定位年龄/数值、地图可通行性 | frames.map_frame、validation.pose_timeout_s、地图；不再等待连续帧 |

## 修改、验证和版本记录

```bash
cd /home/yl/my_project/uav_competition
git diff -- config/mission.yaml src/competition/rmtt_mission/config/mission.yaml
./scripts/test_offline.sh
```

参数通过离线校验后，实机地面重启 PROGRAM，再核对日志中的生效行为。
本指南提供操作顺序，工具不会自动启动实机飞行。仿真命令与结果边界见 `SIMULATION_FLOW_TESTS.md`。

## 主 YAML 的完整参数快照

以下表格由本次主 YAML 的叶子项与中文注释整理；后续修改配置时应同步更新文档。
它是说明文档，不作为另一份运行配置加载。

| 参数 | 当前配置值 | 中文说明 |
|---|---|---|
| `system.site_configured` | `true` | 确认真实场地与本文件一致后设 true；false 时拒绝起飞。 |
| `frames.map_frame` | `"map"` | 定位毯 /pose 的 frame_id；任务和导航从这里共用一个名称。 |
| `flight.fixed_height_m` | `1.7` | 唯一的目标/环心高度，米；不用再到其他文件改 center_height_m。 |
| `flight.vehicle_radius_m` | `0.1` | 包括桨叶/保护罩的机体水平半径，米，参与障碍物膨胀和穿环净空检查。 |
| `flight.vehicle_half_height_m` | `0.06` | 机体高度的一半，米，用于穿环净空检查。 |
| `flight.safety_clearance_m` | `0.08` | 机体之外额外保留的安全间距，米。 |
| `flight.takeoff_wait_s` | `3.0` | 发出起飞请求后让驱动自行起飞的等待时间，秒；期间不抢发速度指令。 |
| `takeoff.height_tolerance_m` | `0.12` | 定高阶段允许的高度误差，米；只需进入目标高度 ± 此范围。 |
| `takeoff.stable_time_s` | `0.3` | 高度稳定多久后开始水平反馈，秒；感知与跟踪在升高时已运行。 |
| `takeoff.height_timeout_s` | `30.0` | 定高阶段独立超时，秒；到时仍未达高会明确报告当前高度并请求降落。 |
| `takeoff.vertical_command_limit` | `0.2` | 定高阶段上下指令上限；原来 0.12，现改为 0.20 以加快爬升。不是 m/s。 |
| `gate.use_yaw` | `true` |  |
| `gate.fixed_yaw_rad` | `0.0` | 固定方案的穿越方向，相对本次 start 时的机头方向，弧度，左转为正。 |
| `gate.inner_radius_m` | `0.4` | 圆环内孔半径（内径/2），米；仅用于机体净空检查，不估计深度。 |
| `gate.outer_radius_m` | `0.5` | 圆环外半径（外径/2），米；保留几何配置，不要求外框完整可见。 |
| `visual_servo.roundness_threshold` | `0.92` | 圆度 = 短轴/长轴；仅 use_yaw=false 时作为对正条件，越接近 1 越正。 |
| `visual_servo.bearing_tolerance_rad` | `0.015` | 圆心允许偏离机头的水平角，弧度；0.015 约 0.86 度。 |
| `visual_servo.yaw_tolerance_rad` | `0.03` | 穿环只判断水平圆心和航向/圆度，不检查图像上下偏差。 ToF 只承担独立定高与数据有效性保护，不再作为对正后的额外穿越门槛。 固定 yaw 航向允许误差，弧度；0.03 约 1.7 度。 |
| `visual_servo.lateral_gain` | `0.8` | 图像水平角误差转为横移指令的比例系数；比原来略快。 |
| `visual_servo.lateral_damping` | `0.18` | 圆心水平角变化率的阻尼系数，提前减小横移以降低过冲；0 关闭阻尼。 |
| `visual_servo.approach_bearing_rad` | `0.06` | 允许受控接近的水平角范围，弧度；接近边界时前进降为零，不作为距离门槛。 |
| `visual_servo.approach_yaw_rad` | `0.1` | 受控前进允许的航向误差范围，弧度；误差增大时降低前进指令。 |
| `visual_servo.max_lateral_command` | `0.1` | 横移指令上限，不是米/秒；仍受 navigation 的水平总限幅约束。 |
| `visual_servo.yaw_gain` | `1.0` | 航向误差转为旋转指令的比例系数；旋转指令上限保持原值。 |
| `visual_servo.yaw_integral_gain` | `0.15` | 航向积分增益，帮助消除持续的小角度残差；内部限幅防止积分累积，0 关闭。 |
| `visual_servo.target_lock_frames` | `2` | 至少看到多少张不同时间的有效图像，才开始图像反馈调整。 |
| `visual_servo.aligned_frames` | `3` | 允许无视觉直穿兜底前需要的对正新帧数；粗对准后可先低速闭环接近。 |
| `visual_servo.alignment_settle_s` | `0.35` | 居中停止横移后，用此后采集的新图像确认这么久才允许无视觉兜底，秒。 不累计停车前图像或重复帧；视觉可用时前进过程仍持续纠偏。 |
| `visual_servo.image_timeout_s` | `0.8` | 单张图像允许的最大年龄，秒；包含传输与处理时间，过期不用于控制。 |
| `visual_servo.detection_grace_s` | `1.2` | 短暂漏检允许保留确认/对正进度的时间，秒；漏检时不平移，等新图像。 |
| `visual_servo.search_yaw_direction` | `"ccw"` | 仅 use_yaw=false 时使用：从上往下看，cw 为顺时针右转，ccw 为逆时针左转。 只控制尚未锁定圆环时的搜索方向；锁定后的纠偏方向由图像误差决定。 |
| `visual_servo.search_yaw_command` | `0.3` | 搜索旋转指令的正数幅值；方向由上一项决定。更大更快，但可能错过目标。 use_yaw=true 时搜索及短暂丢环均保持预设航向，不持续旋转。 不超过下面 navigation.controller.command_limit.angular_z；找正的内部限速与它独立。 |
| `visual_servo.target_loss_timeout_s` | `3.0` | 曾锁定圆环后允许等待丢环的时间，秒；等待中停止水平运动，超时降落。 |
| `visual_servo.stage_timeout_s` | `240.0` | 起飞、定高、搜索、找正和穿越的合计时限，秒；已放宽为 4 分钟。 |
| `crossing.forward_command` | `0.14` | 闭环穿越的最大前进指令，不是米/秒；实际指令随水平和航向误差减小。 |
| `crossing.duration_s` | `12.0` | 累计发送正向前进指令的时间上限，秒；沿用原 12 秒试调值，不代表实际距离。 进入穿越后首条有效新定位即可接管，不必跑满；找回目标或进入穿越状态不重置计时。 |
| `crossing.max_blind_duration_s` | `3.0` | 已对正确认后允许的累计无视觉前进上限，秒；试调值，不代表已穿过圆环。 找回图像不会清空该预算；耗尽后停止前进并等待定位。 |
| `crossing.max_duration_s` | `15.0` | 从首次前进开始计算的总时长硬上限，秒，包含中途暂停。 |
| `carpet_navigation.start_xy_m` | `[-1.25, -1.25]` | 比赛路线起点 [x,y]，米，先到这里再去终点。 |
| `carpet_navigation.goal_xy_m` | `[1.25, 1.25]` | 比赛路线终点 [x,y]，米。 |
| `carpet_navigation.localization_timeout_s` | `20.0` | 保护停止前进后继续等待有效新 /pose 的时限，秒；定位必须采集于进入穿越之后。 |
| `carpet_navigation.stage_timeout_s` | `240.0` | 第二阶段总时限，秒，包括等待定位与两段导航。 |
| `carpet_navigation.land_at_finish` | `false` | true 到终点后原地降落；false 到点悬停，可调用 land_now。 |
| `map.bounds.x_min_m` | `-1.5` | 地图 x 的最小值。 |
| `map.bounds.x_max_m` | `1.5` | 地图 x 的最大值。 |
| `map.bounds.y_min_m` | `-1.5` | 地图 y 的最小值。 |
| `map.bounds.y_max_m` | `1.5` | 地图 y 的最大值。 |
| `map.grid_resolution_m` | `0.025` | A* 栅格边长，米；此场地使用 2.5 cm，较粗栅格可能封死窄通道。 |
| `map.obstacles` | `[{"name": "radar_1", "x_m": -0.3, "y_m": -0.45, "radius_m": 0.5}, {"name": "radar_2", "x_m": 0.35, "y_m": 0.55, "radius_m": 0.5}]` | 真实雷达区/障碍物。填写实际半径，程序自动再加机体半径和安全间距。 |
| `navigation.controller.lookahead_m` | `0.15` | 路径跟踪前视距离，米；中间点直接通过，前视线段仍经过原地图碰撞检查。 |
| `navigation.controller.arrival_tolerance.horizontal_position_m` | `0.1` | 水平到达容差，米；后续根据现场定位精度调整。 |
| `navigation.controller.arrival_tolerance.vertical_position_m` | `0.12` | 高度到达容差，米。 |
| `navigation.controller.arrival_tolerance.yaw_rad` | `0.1` | 航向到达容差，弧度；固定航向持续保持。 |
| `navigation.controller.arrival_tolerance.settle_time_s` | `0.2` | 由不同时间戳的新定位确认到达的持续时间，秒。 |
| `navigation.controller.proportional_gain.horizontal` | `0.7` | 水平位置误差（米）到水平指令的比例系数。 |
| `navigation.controller.proportional_gain.vertical` | `0.6` | 高度误差（米）到上下指令的比例系数；第一阶段另用定高控制。 |
| `navigation.controller.proportional_gain.yaw` | `1.0` | 航向误差（弧度）到偏航指令的比例系数。 |
| `navigation.controller.command_limit.linear_xy` | `0.15` | 水平指令向量的长度上限，视觉横移、前进和定时穿越也受此限制。 |
| `navigation.controller.command_limit.linear_z` | `0.12` | 第二阶段及第一阶段正常定高的上下指令上限；爬升阶段使用 takeoff 中的上限。 |
| `navigation.controller.command_limit.angular_z` | `0.35` | 偏航指令绝对值上限。 |
| `camera.calibration.image_width` | `960` | 原始图像宽度，像素，必须与实际图像一致。 |
| `camera.calibration.image_height` | `720` | 原始图像高度，像素，必须与实际图像一致。 |
| `camera.calibration.distortion_model` | `"plumb_bob"` | 相机畸变模型；当前只支持 plumb_bob。 |
| `camera.calibration.camera_matrix.data` | `[929.562627, 0.0, 487.474037, 0.0, 928.604856, 363.165223, 0.0, 0.0, 1.0]` |  |
| `camera.calibration.distortion_coefficients.data` | `[-0.016272, 0.093492, 9.3e-05, 0.002999, 0.0]` |  |
| `camera.extrinsics.mount_pitch_down_deg` | `0.0` | 额外固定下倾角，度，向下为正；当前尚未测量，0 仅保留原外参，不表示已标定。 测得后填写；若下方旋转矩阵已包含安装下倾，此项保持 0，避免重复补偿。 |
| `camera.extrinsics.translation_m` | `[0.0, 0.0, 0.0]` | 相机光心相对机体原点的位置 [前,左,上]，米。 |
| `camera.extrinsics.rotation_matrix` | `[[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]` | 光学系“右下前”到机体系“前左上”的旋转矩阵，行列式应为 +1。 |
| `detection.enable_tracking` | `true` | 是否启用帧间跟踪；true 保留目标身份、预测搜索位置并在局部边缘更新椭圆。 false 每帧独立全图检测，不保留目标记忆；新帧对齐确认和图像时效检查仍有效。 修改后在地面重启 PROGRAM 生效，默认 true 保持现有行为。 |
| `detection.coarse_image_width_px` | `640` | 检测图像最大宽度，像素；640 比 480 更容易保留细环边缘，但计算量稍大。 |
| `detection.min_minor_axis_px` | `32` | 缩小图中椭圆短轴最小长度，像素；拟合前也按轮廓空间跨度过滤小碎片。 太大会漏掉远处的小圆环；此值不限制圆环必须接近正圆。 |
| `detection.canny_low` | `20` | Canny 边缘低阈值；降低可保留较弱边缘，也可能增加背景干扰。 |
| `detection.canny_high` | `60` | Canny 边缘高阈值，必须大于低阈值；降低后更容易接受低对比度边缘。 |
| `detection.max_normalized_fit_error` | `0.06` | 普通圆/椭圆的归一化拟合误差上限，0.06 表示平均径向偏差约 6%。 只做圆形轮廓拟合，不要求内外环配对、边框厚度或亮度关系。 |
