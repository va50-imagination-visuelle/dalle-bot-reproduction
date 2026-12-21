cmake_minimum_required(VERSION 3.0.2)
project(perception_va50)
find_package(catkin REQUIRED COMPONENTS
  rospy sensor_msgs geometry_msgs std_msgs cv_bridge message_generation)
add_message_files(FILES
  DetectedObject.msg ObjectMove2D.msg ObjectMove2DArray.msg
  ObjectMove3D.msg ObjectMove3DArray.msg)
add_service_files(FILES PerceiveScene.srv Convert_2d_to_3d.srv)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)
catkin_package(CATKIN_DEPENDS rospy sensor_msgs geometry_msgs std_msgs cv_bridge message_runtime)
catkin_install_python(PROGRAMS
  scripts/perception_node.py scripts/compare_poses.py
  scripts/convert_2d_to_3d.py scripts/perception_to_robot.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/fork_direction.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch images models DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
