cmake_minimum_required(VERSION 3.10)
project(gz_tcp_relay CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Matches the versions built into ../../workspace/install.
find_package(gz-transport12 REQUIRED)
find_package(gz-msgs9 REQUIRED)

add_executable(gz_tcp_relay bridge.cpp)
target_link_libraries(gz_tcp_relay
  PRIVATE
    gz-transport12::gz-transport12
    gz-msgs9::gz-msgs9)
