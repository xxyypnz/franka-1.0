#!/usr/bin/env bash
set -eo pipefail

ROBOT_IP="${ROBOT_IP:-172.16.0.2}"

source /opt/ros/humble/setup.bash
source /home/data/pnz/real_robot/colcon_ws/install/setup.bash

exec ros2 launch anygrasp_fr3_moveit moveit_user_flange.launch.py robot_ip:="${ROBOT_IP}" "$@"
