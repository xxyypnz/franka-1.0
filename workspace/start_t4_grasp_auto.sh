#!/usr/bin/env bash
set -eo pipefail

cd /home/data/pnz/real_robot

exec bash launch_grasp.sh --no-confirm "$@"
