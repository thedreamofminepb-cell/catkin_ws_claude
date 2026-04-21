cmake_minimum_required(VERSION 2.8.3)
project(path_record_and_track)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  tf
  std_msgs
  message_generation
  serial
  geometry_msgs
  actionlib_msgs 
  actionlib
  roslib
  base_local_planner
)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)


## Generate messages in the 'msg' folder
add_message_files(
  FILES
 )

## Generate services in the 'srv' folder
add_service_files(
  FILES
  finish_record.srv
  start_record.srv
)

# Generate actions in the 'action' folder
add_action_files(
  DIRECTORY action 
  FILES 
  action1.action
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  actionlib_msgs
)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES path_record_and_track
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS 
  message_runtime
)


include_directories(
  ${JSONCPP_INCLUDE_DIRS}
  include
  ${catkin_INCLUDE_DIRS}
)


add_executable(path_record_and_track src/path_record_and_track.cpp)

add_dependencies(path_record_and_track ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS}) #该项让编译器知道要注意编译顺序
target_link_libraries(path_record_and_track
  ${catkin_LIBRARIES}
  ${JSONCPP_LIBRARIES}
)
