cmake_minimum_required(VERSION 3.0.2)
project(circle_xj)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs nav_msgs mavros_msgs tf)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(circle_node src/circle.cpp)
target_link_libraries(circle_node ${catkin_LIBRARIES})
