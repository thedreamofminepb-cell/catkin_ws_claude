#!/bin/bash
source /opt/ros/noetic/setup.bash;
source \$HOME/cartographer/install_isolated/setup.bash;

rosservice call /finish_trajectory 0
#sleep 2
rosservice call /write_state "{filename: '${HOME}/catkin_ws/src/ros_robot_control_json/json/$1/map.pbstream'}"
rosrun cartographer_ros cartographer_pbstream_to_ros_map -map_filestem=${HOME}/catkin_ws/src/ros_robot_control_json/json/$1/map -pbstream_filename=${HOME}/catkin_ws/src/ros_robot_control_json/json/$1/map.pbstream -resolution=0.05
