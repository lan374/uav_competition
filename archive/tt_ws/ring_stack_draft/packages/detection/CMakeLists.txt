cmake_minimum_required(VERSION 3.0.2)
project(detection)
find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs sensor_msgs cv_bridge)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/detection_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
