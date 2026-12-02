# 配置入口

mission.yaml 是相对符号链接，指向 src/competition/rmtt_mission/config/mission.yaml。
这是同一个文件，不是复制配置；从此处编辑即可。修改后地面重启 PROGRAM。
驱动本身的 camera_info 保留在 src/driver/rmtt_driver/config；仿真配置仍在各比赛包的 config/*_sim.yaml。
