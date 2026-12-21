cmake_minimum_required(VERSION 3.0.2)
project(robot_init_va50)
find_package(catkin REQUIRED COMPONENTS moveit_commander rospy sensor_msgs std_msgs tf)
catkin_package(CATKIN_DEPENDS moveit_commander rospy sensor_msgs std_msgs tf)
catkin_install_python(PROGRAMS scripts/init_robot.py scripts/save_pose.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
