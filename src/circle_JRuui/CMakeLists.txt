cmake_minimum_required(VERSION 3.0.2)
project(circle_group5)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp mavros_msgs nav_msgs geometry_msgs std_msgs tf
)

# include/ 放 circle.h；src/circle_node.cpp 用 #include "circle.h"
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(circle_node_1 src/circle_node_1.cpp)
add_dependencies(circle_node_1 ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(circle_node_1 ${catkin_LIBRARIES})
