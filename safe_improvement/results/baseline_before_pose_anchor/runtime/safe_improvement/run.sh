#!/usr/bin/env bash
set -eo pipefail
task_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
task_ws=${NAVLAB_WS:-"$HOME/navlab_safe_agent_ws"}
source /opt/ros/jazzy/setup.bash
source "$task_ws/install/setup.bash"
export NAVLAB_CONTACT_PLUGIN="$task_ws/physics/libnavlab_physics_observer.so"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="$task_root/safe_improvement/config/cyclonedds.xml"
cd "$task_root"
task_output=${1:-"safe_improvement/results/local_$(date +%Y%m%d_%H%M%S)"}
python3 -m safe_improvement.experiment --out "$task_output"
