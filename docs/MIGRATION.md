# 迁移记录（2026-12-03）

原 `sim_ws`、`tt_ws` 均保留，未移动、删除或清理。新仓库从磁盘现状复制，包括驱动仓库尚未提交的修改。
算法仓库在复制前已提交跟踪开关：`096b2b7`；此前功能版 `64b1130`，初始快照 `9500c53`。

| 原来源 | 新位置 |
|---|---|
| sim 项目 `rmtt_mission/perception/navigation` | `src/competition/` |
| tt 项目 `rmtt_driver/description/teleop` | `src/driver/` |
| tt 项目 `rmtt_apriltag` | `src/localization/rmtt_apriltag` |
| tt 项目 `rmtt_tracker`、`learning_tf2`、元包 `rmtt_ros` | `src/legacy/` |
| sim 项目 `rmtt_sim_adapter`、小车和示例资源 | `src/simulation/` |
| sim 项目 `rmtt_tracker`、`rmtt_apriltag` | `src/simulation/rmtt_sim_tracker`、`rmtt_sim_apriltag` |
| Hector / geographic_info / unique_identifier / AprilTag | `src/vendor/` |
| PythonRobotics | `third_party/PythonRobotics` |
| 原入口脚本 | `scripts/`，改为默认读取本仓库环境 |
| 原说明 | `docs/history/`，仅作历史记录，当前入口以根 README 为准 |
| tt geometry2 与 `_ring_stack_wip` | 曾迁入归档，2026-12-06 清理移除；历史内容保留在 Git 中 |

同名包处理没有合并或覆盖任一方的代码：实机保留原包名，仿真副本更名，包内 CMake/package.xml、
launch 引用、Python cfg 导入同步修改。原 `roslaunch rmtt_tracker ...` 的仿真示例现在使用
`roslaunch rmtt_sim_tracker ...`；原仿真 `rmtt_apriltag detection.launch` 使用 `rmtt_sim_apriltag detection.launch`。
实机 AprilTag 配置保留 tt_ws 版本，避免被仿真相机话题和标签尺寸覆盖。

迁移时的行为适配仅包括：

- 启动脚本默认指向新工作空间和统一配置入口，不自动寻找旧 `tt_ws`。
- 规划器将 PythonRobotics 默认位置改为 `third_party/PythonRobotics`。
- 离线回放默认配置改为仓库根目录的统一入口。
- 小车地图 YAML 的绝对图片路径改为同目录图片文件名，地图图片内容保持不变。
- 新增构建、离线测试和来源校验脚本；未复制旧构建产物以验证独立性。

未迁入内容：`.git` 历史目录、build/devel/install、Python 缓存、运行日志、bag、编辑器及助手本地状态。
原始 Git 历史仍在原仓库。原驱动的 `rmtt_core.so`、`rmtt_core18.so` 是运行所需文件，作为明确例外原样保存。
许可证和地图、模型、标签图像等资源保留，不将它们当作缓存删除。
Hector 的 `quadrotor_plugins.gazebo.xacro` 是构建生成文件，清单单独记录，Git 仅保存对应模板。
小车地图的原忽略规则已修正，使迁入的地图图片和 YAML 都纳入版本。

`MIGRATION_SOURCES.json` 保存迁入前每个文件的来源和哈希；`MIGRATION_CHANGES.json` 列出在新仓库发生的
路径/命名适配及新增文件，便于区别复制与修改。没有向远程仓库发布任何内容。

2026-12-06：删除不参与构建的 `archive` 目录。系统 ROS TF2 依赖保持不变，迁移来源与原始哈希移入
`MIGRATION_SOURCES.json` 的 `removed_files`，不再要求这些历史文件存在于当前工作树。
