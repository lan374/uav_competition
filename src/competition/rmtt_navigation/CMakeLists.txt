cmake_minimum_required(VERSION 3.0.2)
project(rmtt_navigation)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  std_msgs
  tf
)

catkin_python_setup()

add_message_files(FILES
  NavigationCommand.msg
  NavigationStatus.msg
  RoutePath.msg
)

generate_messages(DEPENDENCIES
  geometry_msgs
  nav_msgs
  std_msgs
)

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  message_runtime
  nav_msgs
  std_msgs
)

catkin_install_python(
  PROGRAMS scripts/navigation_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
