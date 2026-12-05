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

启动器加载 ROS 环境，默认只启动原版 `/score`；不启动驱动、定位、飞行主控，不调用起飞/降落服务。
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
原版裁判使用 `output="screen"`，恢复直接输出计时。
原始日志也可用 `rqt_console` 按节点 `/score` 查看，
或在本轮 ROS 日志目录的 `score-*.log` 中查看 `test time`。

只检查启动列表、不运行节点：

```bash
./scripts/start_uav_referee.sh --nodes
# 默认仅输出 /score
```

## 原版终端计时（当前默认）

恢复tt_ws直接运行原版脚本时的输出形式，使用本次指定的新裁判内容，未改回旧雷达坐标。
`./scripts/start_uav_referee.sh` 默认只启动 `/score`，`output="screen"`：

```text
[INFO] [...]: start timing!
[INFO] [...]: test time: 0:00:00.001207
[INFO] [...]: test time: 0:00:00.012093
```

原版约每0.01秒输出一次；进入裁判终点范围后时间冻结，但持续打印最终值。
原版没有总分输出。辅助分数显示节点保留为可选功能，默认关闭：

```bash
./scripts/start_uav_referee.sh show_console:=true
```

可选显示仅汇总原版可核验的起点10、终点20、完赛未触雷20；其余项目待人工确认。
若启用，应与裁判同时启动；中途加入无法追溯此前事件。新一轮重启整个裁判命令。

## 启动时提示 set ext led failed

2026-12-05现场日志确认：错误来自rmtt_driver的SDK扩展灯指令，裁判仍能继续计时。
原二进制核心的_led_cb把ColorRGBA浮点通道原样传给SDK，生成例如
`EXT led 0.0 255.0 0.0`。驱动入口现用子类覆盖该回调，将通道转为整数，
生成`EXT led 0 255 0`（绿灯）或`EXT led 255 255 0`（黄灯）。
原score.py和二进制核心均未改，计时与飞行指令不受此补丁修改。
落地后重启驱动及裁判，使新的回调生效；仅重启裁判不会替换已运行驱动中的回调。
SDK编码已通过模拟客户端验证，实机灯光仍需现场确认；若整数指令也失败，需继续检查扩展板响应。
