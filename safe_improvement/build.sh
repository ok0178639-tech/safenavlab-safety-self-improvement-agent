#!/usr/bin/env bash
set -eo pipefail
task_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
task_ws=${NAVLAB_WS:-"$HOME/navlab_safe_agent_ws"}
source /opt/ros/jazzy/setup.bash
cd "$task_root"
colcon --log-base "$task_ws/log" build --base-paths safe_improvement/upstream/localization_recovery_04/src --build-base "$task_ws/build" --install-base "$task_ws/install" --symlink-install
cmake -S safe_improvement/native -B "$task_ws/physics" -DCMAKE_BUILD_TYPE=Release
cmake --build "$task_ws/physics" -j2
printf 'Built ROS package and read-only physics observer. Run: bash safe_improvement/run.sh\n'
