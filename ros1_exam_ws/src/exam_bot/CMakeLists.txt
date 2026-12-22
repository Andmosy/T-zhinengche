cmake_minimum_required(VERSION 3.0.2)
project(exam_bot)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  gazebo_ros
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs gazebo_ros
)

catkin_install_python(PROGRAMS
  scripts/trajectory_control.py
  scripts/obstacle_avoidance.py
  scripts/avoidance_core.py
  scripts/trajectory_core.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds rviz config models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
