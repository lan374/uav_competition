cmake_minimum_required(VERSION 3.0.2)
project(route_planner)
find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs nav_msgs)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/route_planner_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
