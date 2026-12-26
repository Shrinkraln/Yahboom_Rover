#!/bin/bash
set -eo pipefail
if ! command -v ros2 >/dev/null; then source /opt/ros/humble/setup.bash; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ "${1:-}" == save ]]; then
    ros2 service call /rover/save_survey std_srvs/srv/Trigger '{}'
    mkdir -p "$root/maps_local"
    dir=$(mktemp -d "$root/maps_local/$(date +%Y%m%d-%H%M%S)-XXXXXX")
    ros2 run nav2_map_server map_saver_cli -t /survey/map -f "$dir/map" --ros-args -p save_map_timeout:=8.0
    test -s "$dir/map.yaml" && test -s "$dir/map.pgm" || exit 1
    echo "已保存 $dir"
    exit 0
fi
/usr/bin/python3 -s "$root/host/map_tf.py" "$@" &
tf_pid=$!
cleanup() {
    trap - EXIT INT TERM
    kill -TERM "${cost_pid:-$tf_pid}" "$tf_pid" "${slam_pid:-$tf_pid}" 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
sleep 1
if ! kill -0 "$tf_pid" 2>/dev/null; then wait "$tf_pid"; exit 1; fi
"$(ros2 pkg prefix slam_toolbox)/lib/slam_toolbox/async_slam_toolbox_node" --ros-args -r __node:=slam_toolbox -r /map:=/slam/full_map --params-file "$root/config/rover_slam.yaml" &
slam_pid=$!
folder="$root/maps_local/$(date +%Y%m%d-%H%M%S)-$$"
/usr/bin/python3 -s "$root/host/costmap.py" record "$folder" &
cost_pid=$!
wait -n "$tf_pid" "$slam_pid" "$cost_pid"
