cmake_minimum_required(VERSION 3.0.2)
project(error404_description)

find_package(catkin REQUIRED COMPONENTS
  robot_state_publisher
  xacro
)

catkin_package(
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)