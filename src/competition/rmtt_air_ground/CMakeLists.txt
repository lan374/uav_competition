cmake_minimum_required(VERSION 3.0.2)
project(rmtt_air_ground)
find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs nav_msgs)
catkin_package()
catkin_install_python(PROGRAMS scripts/ground_follow.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config urdf DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
