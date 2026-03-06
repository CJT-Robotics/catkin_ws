cmake_minimum_required(VERSION 3.0.2)
project(robotModel)

find_package(catkin REQUIRED)

catkin_package(
)

include_directories(
)

install(PROGRAMS
    scripts/wheel_tf_broadcaster.py
    scripts/tf_manager.py
    scripts/phidget_tf.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
