cmake_minimum_required(VERSION 3.0.2)
project(rmtt_perception)
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  message_filters
  rospy
  sensor_msgs
  std_msgs
  tf
)

catkin_python_setup()

catkin_package()

catkin_install_python(
  PROGRAMS scripts/perception_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
