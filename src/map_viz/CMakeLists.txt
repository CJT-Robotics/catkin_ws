cmake_minimum_required(VERSION 3.0.2)
project(map_viz)

find_package(catkin REQUIRED COMPONENTS
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
)

# PCL Bibliothek finden
find_package(PCL REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES map_visualizer
#  CATKIN_DEPENDS pcl_conversions pcl_ros roscpp sensor_msgs
#  DEPENDS system_lib
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Executable definieren
add_executable(map_accumulator_node src/map_accumulator.cpp)

# Bibliotheken linken
target_link_libraries(map_accumulator_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)