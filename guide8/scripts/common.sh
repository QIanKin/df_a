#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=${GUIDE8_WS:-"$root/build/guide8"}
source "$ws/devel/setup.bash"
model=${1:-direct}
case "$model" in direct|memory|accepted) ;; *) echo "Use direct, memory or accepted";exit 1;; esac
export LD_LIBRARY_PATH="${ONNXRUNTIME_ROOT:?set ONNXRUNTIME_ROOT}/lib:${LD_LIBRARY_PATH:-}"
(cd "$root/guide8/models" && sha256sum -c SHA256SUMS)
policy=$model
if [[ $policy == accepted ]]; then model=memory; fi
graph="$root/guide8/models/$model.onnx"
cloud=${GUIDE8_CLOUD:-/laserMapping/cloud_registered}
odom=${GUIDE8_ODOM:-/laserMapping/odometry}
world=${GUIDE8_WORLD:-camera_init}
body=${GUIDE8_BODY:-body}
raw=${GUIDE8_RAW:-/livox/lidar}
cal=
raw_args=()
if [[ -n ${GUIDE8_CAL:-} ]]; then
  cal=$(realpath -e "$GUIDE8_CAL")
  [[ -s $cal && $raw != "$cloud" && $raw != "$odom" ]] || exit 2
  raw_args=("$raw" "$cal")
else
  echo 'Registered-only diagnostic. Ray coverage UNKNOWN.'
fi
