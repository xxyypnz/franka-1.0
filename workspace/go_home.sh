#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /home/data/pnz/real_robot/colcon_ws/install/setup.bash

exec python3 /home/data/pnz/workspace/fr3_go_home.py "$@"
