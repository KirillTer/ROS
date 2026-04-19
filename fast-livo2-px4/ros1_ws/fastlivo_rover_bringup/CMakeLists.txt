cmake_minimum_required(VERSION 3.10)
project(fastlivo_rover_bringup)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY launch config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
