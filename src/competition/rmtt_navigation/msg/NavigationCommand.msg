std_msgs/Header header
uint64 route_id
# 机体前、左、上坐标系的 cmd_vel 控制量；数值范围由控制器配置限制。
# 二进制驱动没有公开物理单位，实机使用前需逐轴确认。
geometry_msgs/Twist twist
