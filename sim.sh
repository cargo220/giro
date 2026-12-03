#!/usr/bin/env bash
# giro 셀 시뮬레이션(Gazebo Fortress)을 띄운다. Mirobot 메시가 없으면 먼저 받는다.
# 넘긴 인자는 그대로 ros2 launch로 간다.
#
#   ./sim.sh
#   ./sim.sh rviz:=true
#   ./sim.sh gui:=false
# 팔은 다른 터미널에서 python3 sim/sim_move.py demo 처럼 움직인다(sim.md).

set -eu

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP=/opt/ros/humble/setup.bash

if [ ! -f "$ROOT/sim/mirobot/meshes/base_link.STL" ]; then
    "$ROOT/sim/fetch_mirobot.sh"
fi
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u
exec ros2 launch "$ROOT/sim/launch/giro_sim.launch.py" "$@"
