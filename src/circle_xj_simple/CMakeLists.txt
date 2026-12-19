cmake_minimum_required(VERSION 3.0.2)
project(circle_xj_simple)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  mavros_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs mavros_msgs
)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(circle_node src/circle_node.cpp)
target_link_libraries(circle_node ${catkin_LIBRARIES})

install(PROGRAMS
  scripts/run_sim.sh
  scripts/run_flight.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
