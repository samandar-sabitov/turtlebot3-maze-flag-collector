cmake_minimum_required(VERSION 3.0.2)
project(viberobots_maze_navigation)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  actionlib_msgs
  actionlib
  move_base_msgs
  tf
  tf2_ros
  visualization_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/flag_collector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch param maps rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
