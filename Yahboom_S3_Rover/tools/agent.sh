#!/usr/bin/env bash
set -eo pipefail
if ! command -v ros2 >/dev/null; then
    source /opt/ros/humble/setup.bash
fi
if [ -f "$HOME/microros_ws/install/setup.bash" ]; then
    source "$HOME/microros_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
exec ros2 run micro_ros_agent micro_ros_agent udp4 --port "${1:-9999}"
