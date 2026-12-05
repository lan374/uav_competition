# 独立裁判节点

使用本次提供的原版文件：
`/home/yl/Documents/xwechat_files/wxid_5i4mn827cef022_efbf/msg/file/2026-11/score.py`。
仓库运行副本为 `src/competition/rmtt_referee/scripts/score.py`，逐字节复制，未改逻辑或参数。
SHA-256：`357e6fd5ce0366daa1018fc2fbac3f3356f6c8b6bb85e0c336e2debd714478d4`。
历史 `rmtt_tracker/scripts/score.py` 不作为这个入口的裁判，也未改动。

## 启动

独立终端、在本工作空间执行：

```bash
./scripts/start_uav_referee.sh
```

启动器加载 ROS 环境，启动原版 `/score` 和只读终端 `/score_console`；不启动驱动、定位、飞行主控，不调用起飞/降落服务。
可在当前源码工作空间直接使用，无需先重新构建。`./scripts/build.sh real` 同时包含新包；
构建并加载环境后，也可使用标准入口：

```bash
source /opt/ros/noetic/setup.bash
source devel_isolated/setup.bash
roslaunch rmtt_referee score.launch
```

裁判与驱动、定位及主控使用同一个 ROS master。保持裁判独立运行，飞行程序重启不会重置它；
重新启动裁判会按原版逻辑重新计时。一次只运行一个裁判，避免同名节点及灯光输出冲突。
计时从裁判启动、初始化灯光结束后开始，不从起飞或到起点开始；这是原件行为。

## 原版判定与输出

- 订阅 `/mission_pad_id`：编号1时向 `/mled` 发布字符1。
- 订阅 `/pose`：距起点 `(-1.25,-1.25)` 小于0.35米时显示2；
  距终点 `(1.25,1.25)` 小于0.35米时显示3并停止更新耗时。
- 雷达中心 `(-0.30,-0.45)`、`(0.35,0.55)`，水平距离严格小于0.50米时通过 `/led` 亮黄灯。
- 启动时 `/led` 设绿灯，运行时持续记录 `test time`。原版没有累计分数话题，也不负责降落。

裁判输出保留原版 `/mled`、`/led`，不是纯只读节点；飞行控制仍完全由任务主控负责。
原版裁判使用 `output="log"`，避免100Hz计时日志刷屏；新增终端节点使用 `output="screen"`。
原始日志也可用 `rqt_console` 按节点 `/score` 查看，
或在本轮 ROS 日志目录的 `score-*.log` 中查看 `test time`。

只检查启动列表、不运行节点：

```bash
./scripts/start_uav_referee.sh --nodes
# 输出 /score 和 /score_console
```

## 终端显示

仍使用上面的 `./scripts/start_uav_referee.sh`，默认开启终端显示；原版脚本不变。
显示节点只订阅原版 `/score` 发布的 `/mled`、`/led` 和 `/rosout_agg` 中的裁判计时日志，
不发布控制/灯光指令，也不以任务主控宣称的完成状态替代裁判输出。
最多每秒一条且仅内容变化时输出；原版到点后冻结的耗时也会保持不变。

```text
[裁判] 耗时=0:00:32 | 起点=已到(+10) | 终点=已到(+20) | 雷达=未触发(+20) | 自动核验分=50/50 | 其余70分待确认
```

按本次《15_课程比赛规则.pdf》的计分表，满分120：起飞上升旋转20、穿环30、起点10、终点20、
路径跟踪未触雷20、无人车到终点20。文件来源：
`/home/yl/Documents/xwechat_files/wxid_5i4mn827cef022_efbf/msg/file/2026-11/15_课程比赛规则.pdf`。
终端汇总可以直接由裁判输出核验的起点10、终点20、完赛未触雷20，共50分；
其余70分必须人工/额外传感证据确认，不伪造总分。未到终点时不提前发放避雷20分。
反复显示2/3不重复加分，黄灯触发后锁存为已触雷；只有 `/score` 的消息参与统计。
这是本地辅助核验，不是原版新增的官方计分输出。

应与裁判同时启动；单独中途加入/重启显示节点无法追溯已发生的原版灯光和标记事件。
每次新尝试重启整个启动命令，显示统计随之清空；不要只重启其中一个节点。
如仅需原版裁判、不显示辅助终端：

```bash
./scripts/start_uav_referee.sh show_console:=false
```
