cmake_minimum_required(VERSION 3.0.2)
project(circle_group5)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  nav_msgs
  geometry_msgs
  std_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(circle_node src/circle_node.cpp)
target_link_libraries(circle_node ${catkin_LIBRARIES})
