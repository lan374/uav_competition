cmake_minimum_required(VERSION 3.0.2)
project(rmtt_referee)
find_package(catkin REQUIRED COMPONENTS geometry_msgs rosgraph_msgs rospy std_msgs)
catkin_package()
catkin_install_python(PROGRAMS scripts/score.py scripts/score_console.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
