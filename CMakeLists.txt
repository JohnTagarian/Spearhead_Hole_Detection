cmake_minimum_required(VERSION 3.0.2)
project(spearhead_cam_detection)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  dynamic_reconfigure
)

## Generate the dynamic-reconfigure config module from cfg/*.cfg.
## Must come AFTER find_package and BEFORE catkin_package.
generate_dynamic_reconfigure_options(
  cfg/SpearheadCam.cfg
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs cv_bridge dynamic_reconfigure
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Python node — install so `rosrun spearhead_cam_detection spearhead_detector.py` works
catkin_install_python(PROGRAMS
  scripts/spearhead_detector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
