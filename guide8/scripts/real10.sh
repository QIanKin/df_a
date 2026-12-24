#!/usr/bin/env bash
set -eo pipefail
[[ $# -ge 3 ]] || { echo 'real10.sh static.bag calibration.txt output_parent [frame ...]'; exit 2; }
unset ROS_NAMESPACE
export GUIDE8_CAL="$(realpath -e "$2")"
source "$(dirname "$0")/common.sh" direct
input=$(realpath -e "$1")
mkdir -p "$3"
out=$(mktemp -d "$(realpath "$3")/real10.XXXXXXXX")
echo "$out"
shift 3
if (($#==0));then set -- 25 100 195;fi
cd "$out"
export ROS_HOME="$out/ros" ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost
port=$(python3 -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
export ROS_MASTER_URI=http://127.0.0.1:$port
rosmaster -p "$port" >master.log 2>&1 &
master=$!
trap 'kill "$master" 2>/dev/null || true; wait "$master" || true' EXIT
for i in {1..50}; do
  kill -0 "$master"
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep .1
done
kill -0 "$master"
rosparam load "$root/guide8/scripts/offline.yaml" /guide8_field_offline
if [[ -n ${GUIDE8_REAL12_FLOOR_FILE:-} ]];then
  [[ -s "$GUIDE8_REAL12_FLOOR_FILE" ]] || exit 2
  cp "$GUIDE8_REAL12_FLOOR_FILE" floor_m.txt
  rosparam set /guide8_field_offline/mapless/ground_z_m -- "$(cat floor_m.txt)"
fi
rosparam set /guide8_field_offline/guide8_model "$graph"
rosparam set /guide8_field_offline/guide8_accepted "$([[ $policy == accepted ]] && echo true || echo false)"
export DF_P129=sweep DF_P130_UNIFIED=1
exe="$ws/devel/lib/diff_planner/guide8_field_offline"
sha256sum "$input" "$graph" "$cal" "$exe" "$root/guide8/scripts/offline.yaml" >inputs.sha256
for idx in "$@"; do
  [[ $idx =~ ^[0-9]+$ ]] || exit 2
  for arm in A B C; do
    dest="$idx-$arm"
    mkdir "$dest"
    echo "$dest"
    (cd "$dest"; "$exe" "$input" "$cal" "$arm" "$idx" "$cloud" "$odom" "$raw" "$world" "$body") >"$dest/run.log" 2>&1 || { tail -12 "$dest/run.log";exit 1; }
    tail -1 "$dest/result.tsv"
  done
  cmp "$idx-B/points.csv" "$idx-C/points.csv"
done
python3 "$root/guide8/scripts/real10_summary.py"
