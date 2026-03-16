cmake_minimum_required(VERSION 3.0.2)
project(cjt_mapper)

find_package(catkin REQUIRED COMPONENTS 
    pcl_conversions 
    pcl_ros 
    roscpp 
    sensor_msgs 
    tf2_ros
    std_srvs
)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

add_executable(cjt_mapper_node src/cjt_mapper_node.cpp)
target_link_libraries(cjt_mapper_node ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(cjt_mapper_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS cjt_mapper_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)