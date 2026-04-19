cmake_minimum_required(VERSION 3.10)
project(gz_ros1_bridge CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs std_msgs)
find_package(gz-transport12 REQUIRED)
find_package(gz-msgs9 REQUIRED)

catkin_package(CATKIN_DEPENDS roscpp sensor_msgs std_msgs)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(gz_ros1_bridge_node src/bridge_node.cpp)
target_link_libraries(gz_ros1_bridge_node
  ${catkin_LIBRARIES}
  gz-transport12::gz-transport12
  gz-msgs9::gz-msgs9)

install(TARGETS gz_ros1_bridge_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
