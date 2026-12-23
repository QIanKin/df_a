#!/usr/bin/env bash
set -eo pipefail
[[ $# == 3 ]] || { echo 'offline.sh direct|memory|accepted sim.bin output_parent'; exit 2; }
source "$(dirname "$0")/common.sh" "$1"
input=$(realpath -e "$2")
mkdir -p "$3"
out=$(mktemp -d "$(realpath "$3")/offline.XXXXXXXX")
echo "$out"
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
rosparam load "$root/guide8/scripts/offline.yaml" /guide8_offline
rosparam set /guide8_offline/guide8_model "$graph"
rosparam set /guide8_offline/guide8_accepted "$([[ $policy == accepted ]] && echo true || echo false)"
export DF_P129=sweep DF_P130_UNIFIED=1
sha256sum "$input" "$graph" "$root/guide8/scripts/offline.yaml" >inputs.sha256
"$ws/devel/lib/diff_planner/guide8_offline" "$input" 2>&1 | tee run.log
python3 - "$policy" <<'PY'
import csv,json,sys
with open('checks.tsv') as f:
    checks=list(csv.DictReader(f,delimiter='\t'))
for row in checks:
    row.update(passed=bool(int(row['passed'])), probes=int(row['probes']),reject_time_s=float(row['reject_time_s']),max_reach_m=float(row['max_reach_m']))
    print(row)
reasons={r['case']:r['reason'] for r in checks}
if 'stale' not in reasons['stale'] or 'measured-body clearance' not in reasons['injected_body_hit']:
    sys.exit('Negative controls rejected for unexpected reasons')
with open('summary.json','w') as f:
    json.dump(dict(model=sys.argv[1],simulation_only=True,flight_authorized=False,
                   guided=True,mocha_solved=True,checks=checks),f,indent=2)
PY
