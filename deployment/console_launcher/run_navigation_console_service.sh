#!/usr/bin/env bash
set -e
cd /home/wheeltec/robocup_ws
mkdir -p .runtime/navigation
set -a
source /home/wheeltec/.config/robocup-navigation/console.env
set +a
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
source /home/wheeltec/robocup_ws/install/setup.bash
printf '%s\n' "$$" > .runtime/navigation/console.pid
exec /home/wheeltec/robocup_ws/install/robocup_navigation/lib/robocup_navigation/navigation_console --mode ros --allow-local-access --bind 0.0.0.0 --port 8766 --data-dir /home/wheeltec/robocup_ws/.runtime/navigation
