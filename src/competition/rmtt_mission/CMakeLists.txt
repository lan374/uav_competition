cmake_minimum_required(VERSION 3.0.2)
project(rmtt_mission)
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  nav_msgs
  rmtt_navigation
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
)

catkin_python_setup()

catkin_package(CATKIN_DEPENDS rmtt_navigation)

catkin_install_python(
  PROGRAMS
    scripts/competition_node.py
    scripts/console_monitor.py
    scripts/map_debug_node.py
    scripts/mission_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch web DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
