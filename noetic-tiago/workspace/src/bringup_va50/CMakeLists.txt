cmake_minimum_required(VERSION 3.0.2)
project(bringup_va50)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/perception_pick_place.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
