#!/bin/bash

cd "$(dirname "$0")"
source entorno.sh || exit 1

ros2 launch turtlebot_gazebo run_turtlebot_gazebo.launch.py \
    robot_type:=turtlebot3_burger \
    robot_file:=turtlebot3_burger.urdf \
    world_name:=empty.sdf
