#!/bin/bash
set -eo pipefail
if ! command -v ros2 >/dev/null; then source /opt/ros/humble/setup.bash; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ "${1:-}" == save ]]; then
    # Optional extra copy. The final result is saved by the recorder at exit.
    exec ros2 service call /rover/save_survey std_srvs/srv/Trigger '{}'
fi

# A second writer would mix /tf and /survey/map with the previous session.
exec 9<"$root"
flock -n 9 || { echo "已有建图进程，请先停车并在原终端按 Ctrl+C。" >&2; exit 1; }
if [[ $# == 0 ]]; then set -- preview --laser 0 0 0 0; fi
slam="$(ros2 pkg prefix slam_toolbox)/lib/slam_toolbox/async_slam_toolbox_node"
run_id="$(date +%Y%m%d-%H%M%S-%N)-$$"
folder="$root/maps_local/$run_id"
# Never subscribe to the previous SLAM writer's retained map.
export ROVER_SLAM_TOPIC="/slam/session_${run_id//-/_}/full_map"
pids=()
recorder=""
finish() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    if [[ -n "$recorder" ]]; then
        wait "$recorder" || rc=1
    fi
    wait || true
    if [[ -s "$folder/map.npz" && -s "$folder/map.pgm" && -s "$folder/map.yaml" ]]; then
        echo "本轮已保存 $folder"
    else
        echo "本轮没有保存完整地图，请检查上方日志。以前的地图未改动。" >&2
        rc=1
    fi
    exit "$rc"
}
trap finish EXIT
trap 'exit 0' INT TERM
echo "开始新一轮建图。停车后在这里按 Ctrl+C 保存并结束。"
/usr/bin/python3 -s "$root/host/map_tf.py" "$@" &
pids+=("$!")
"$slam" --ros-args -r __node:=slam_toolbox -r "/map:=$ROVER_SLAM_TOPIC" --params-file "$root/config/rover_slam.yaml" &
pids+=("$!")
/usr/bin/python3 -s "$root/host/costmap.py" record "$folder" &
recorder=$!
pids+=("$recorder")
# Any worker dying ends this session. The EXIT trap waits for disk writes.
wait -n "${pids[@]}" || true
exit 1
