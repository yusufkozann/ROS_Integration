cmake_minimum_required(VERSION 3.0.2)
project(robotcraft2024_driver_g2)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  rosserial_arduino
  rosserial_python
  sensor_msgs
  std_msgs
  tf
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    nav_msgs
    roscpp
    rospy
    rosserial_arduino
    rosserial_python
    sensor_msgs
    std_msgs
    tf
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(square_test src/square_test.cpp)
add_dependencies(square_test ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(square_test ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/robot_driver.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS square_test
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
