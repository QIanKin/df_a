#!/usr/bin/env bash
# Open a GPU-rendered RViz window for the running Noetic simulator on WSLg.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
simulator=${DF_CONTAINER:-df-a-sim}
case "${1:-narrow}" in
    open|wide|narrow|slalom|low_wall|narrow_step) config=formation.rviz ;;
    mixed_course) config=formation_mixed.rviz ;;
    original_forest|forest_clearing) config=formation_forest.rviz ;;
    *) echo "Unknown formation scenario: $1" >&2; exit 2 ;;
esac
if [[ ! -c /dev/dxg || ! -d /usr/lib/wsl/lib || ! -S /tmp/.X11-unix/X0 || "${DISPLAY:-}" != :0 ]]; then
    echo 'A WSLg desktop session with /dev/dxg is required.' >&2
    exit 1
fi
if [[ "$(docker inspect -f '{{.State.Running}} {{index .Config.Labels "df-a.workspace"}}' "$simulator")" != "true $repo" ]]; then
    echo "Start the simulator container for this checkout first: $simulator" >&2
    exit 1
fi
sim_image=$(docker inspect -f '{{.Image}}' "$simulator")

exec docker run --rm --init \
    --network "container:$simulator" \
    --device /dev/dxg \
    --mount type=bind,source=/usr/lib/wsl,target=/usr/lib/wsl,readonly \
    --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly \
    --mount "type=bind,source=$repo/formation,target=/formation,readonly" \
    -e DISPLAY -e "ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}" \
    -e ROS_IP=127.0.0.1 -e QT_QPA_PLATFORM=xcb -e DISABLE_ROS1_EOL_WARNINGS=1 \
    -e LIBGL_ALWAYS_SOFTWARE=0 -e GALLIUM_DRIVER=d3d12 -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
    "$sim_image" bash -c '
        source /opt/ros/noetic/setup.bash
        if ! glxinfo -B | grep -F "OpenGL renderer string: D3D12"; then
            echo "WSLg hardware rendering is unavailable in this image." >&2
            exit 1
        fi
        exec rviz -d "$1"
    ' bash "/formation/$config"
