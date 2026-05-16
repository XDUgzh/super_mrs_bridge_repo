cmake_minimum_required(VERSION 3.0.2)
project(super_mrs_bridge)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mrs_msgs
  nav_msgs
  quadrotor_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
)

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    mrs_msgs
    nav_msgs
    quadrotor_msgs
    rospy
    sensor_msgs
    std_msgs
    std_srvs
    tf2_ros
)

catkin_install_python(PROGRAMS
  scripts/cloud_registered_relay.py
  scripts/rviz_goal_relay.py
  scripts/super_mrs_bridge_node
  scripts/super_mrs_mission_manager_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  launch
  config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
