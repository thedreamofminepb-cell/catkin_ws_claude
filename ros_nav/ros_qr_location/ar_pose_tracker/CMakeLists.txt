cmake_minimum_required(VERSION 2.8.3)
project(ar_pose_tracker)


set(OpenCV_DIR /usr/share/OpenCV/)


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
  set_target_id.srv
  tracker_save.srv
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
#  LIBRARIES ar_pose_tracker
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

catkin_install_python(PROGRAMS
  scripts/ar_read.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)


add_executable(ar_pose_track src/ar_pose_track.cpp)

add_dependencies(ar_pose_track ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS}) #该项让编译器知道要注意编译顺序
target_link_libraries(ar_pose_track
  ${catkin_LIBRARIES}
  ${JSONCPP_LIBRARIES}
)

add_executable(ar_pose_tf src/ar_pose_tf.cpp)
target_link_libraries(ar_pose_tf ${catkin_LIBRARIES} ${Boost_LIBRARIES})
