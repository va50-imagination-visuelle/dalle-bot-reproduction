cmake_minimum_required(VERSION 3.0.2)
project(va50_robot_control)
find_package(catkin REQUIRED COMPONENTS
  actionlib actionlib_msgs gazebo_msgs geometry_msgs moveit_commander moveit_msgs
  perception_va50 rospy sensor_msgs tf trajectory_msgs)
catkin_package(CATKIN_DEPENDS
  actionlib actionlib_msgs gazebo_msgs geometry_msgs moveit_commander moveit_msgs
  perception_va50 rospy sensor_msgs tf trajectory_msgs)
catkin_install_python(PROGRAMS
  script/pick_place_perception.py script/push_plate_gazebo.py
  script/push_knife_gazebo.py script/rearrange_knife_gazebo.py
  script/publish_simulated_scene_poses.py script/run_three_moves_gazebo.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# Scripts also import one another through the package source/share directory.
install(DIRECTORY script/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/script
  FILES_MATCHING PATTERN "*.py" PATTERN "__pycache__" EXCLUDE)
