#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
colcon build --packages-select grain_excavator_sim --symlink-install
source install/setup.bash
if [[ "${1:-}" == "manual" ]]; then
    shift
    exec ros2 launch grain_excavator_sim demo.launch.py manual:=true "$@"
elif [[ "${1:-}" == "lidar" ]]; then
    shift
    exec ros2 launch grain_excavator_sim demo.launch.py autonomy:=true drive:=dtt_hydraulic \
        lidar_test:=true camera:=false gui:=false rviz:=true "$@"
elif [[ "${1:-}" == "bulk" ]]; then
    shift
    exec ros2 launch grain_excavator_sim demo.launch.py autonomy:=true drive:=dtt_hydraulic \
        config:=src/grain_excavator_sim/config/ship_bulk.yaml camera:=false "$@"
elif [[ "${1:-}" == "auto" ]]; then
    shift
    exec ros2 launch grain_excavator_sim demo.launch.py autonomy:=true drive:=dtt_hydraulic "$@"
elif [[ "${1:-}" == "check" ]]; then
    pkg=src/grain_excavator_sim
    world=$(mktemp --suffix=.world)
    trap 'rm -f "$world"' EXIT
    python3 "$pkg/scripts/world.py" "${2:-$pkg/config/demo.yaml}" "$world"
    ros2 run grain_excavator_sim check_cycle "$world" "${@:3}"
else
    exec ros2 launch grain_excavator_sim demo.launch.py "$@"
fi
