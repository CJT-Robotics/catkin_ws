cmake_minimum_required(VERSION 2.8.3)
project(skid_steering)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  joy
  roscpp
)

catkin_package(
  CATKIN_DEPENDS joy roscpp
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ../interface/can
  ../drive
  /usr/local/include
)

add_executable(skid_steering_node
  src/skid_steering_node.cpp
  src/SkidSteering.cpp
  ../drive/MotorControllerCAN.cpp
  ../drive/AddonShieldCAN.cpp
  ../interface/can/SocketCAN.cpp
  ../interface/can/SocketCANObserver.cpp
)

target_link_libraries(skid_steering_node
  ${catkin_LIBRARIES}
)

install(TARGETS skid_steering_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)