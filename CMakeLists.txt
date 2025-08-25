cmake_minimum_required(VERSION 3.0.2)
project(driver_watchdog)

catkin_package()

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_updater
  roscpp
)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

add_executable(driver_watchdog src/driver_watchdog.cpp)

target_link_libraries(driver_watchdog ${catkin_LIBRARIES})

install(TARGETS driver_watchdog
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
