cmake_minimum_required(VERSION 3.0.2)
project(rmtt_sim_adapter)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  sensor_msgs
  std_msgs
)

catkin_package()

catkin_install_python(
  PROGRAMS
    scripts/competition_flow_adapter.py
    scripts/simulator_adapter.py
    scripts/takeoff_land_adapter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
