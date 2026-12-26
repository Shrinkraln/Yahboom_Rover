#!/bin/bash
# Run from the rover root. No ROS imports and no publisher unless explicitly live.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
python="$root/.venv/bin/python"
if [[ ! -x "$python" ]]; then python=python3; fi
bridge="$root/stage3/final/web_bridge.py"
if [[ "${1:-}" == demo && $# == 1 ]]; then
    tmp="$(mktemp -d)"
    trap 'rm -f "$tmp/map.npz" "$tmp/places.json"; rmdir "$tmp"' EXIT
    PYTHONPATH="$root/host" "$python" - "$tmp" <<'PY'
from pathlib import Path
import sys
import numpy as np
from costmap import snapshot, mark
folder = Path(sys.argv[1])
grid = np.zeros((40,40), dtype=np.int8)
grid[:18,25] = 100
snapshot(folder, grid, (0.,0.,0.,.05))
mark(folder, "近点", .8, 1., ["A"], .25)
mark(folder, "绕行点", 1.65, .75, ["B"], .25)
PY
    "$python" "$bridge" --navigate "$tmp" --footprint 200 50
    exit
fi
if [[ $# -lt 3 || "$1" == demo ]]; then
    echo "用法：bash tools/navigate.sh demo 或 bash tools/navigate.sh 地图目录 R毫米 M毫米 [--live --laser X Y Z A]" >&2
    exit 2
fi
folder="$1"; radius="$2"; margin="$3"; shift 3
for arg in "$@"; do
    if [[ "$arg" == --live ]]; then
        exec 9<"$root"
        flock -n 9 || { echo "请先结束建图和其他导航进程" >&2; exit 1; }
        if ! command -v ros2 >/dev/null; then source /opt/ros/humble/setup.bash; fi
        export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
        break
    fi
done
exec "$python" "$bridge" --navigate "$folder" --footprint "$radius" "$margin" "$@"
