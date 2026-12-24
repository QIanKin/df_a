#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=${1:-"$root/build/guide8"}
source "$ws/devel/setup.bash"
set -u
export LD_LIBRARY_PATH="${ONNXRUNTIME_ROOT:?set ONNXRUNTIME_ROOT}/lib:${LD_LIBRARY_PATH:-}"
(cd "$root/guide8/models" && sha256sum -c SHA256SUMS)
bin="$ws/devel/lib/diff_planner"
for name in diff_planner_node traj_server guide8_shadow guide8_offline guide8_field_offline; do
  [[ -x $bin/$name ]]
  deps=$(ldd -r "$bin/$name" 2>&1)
  if grep -E 'not found|undefined symbol' <<<"$deps"; then exit 1; fi
done
"$bin/guide8_shadow" --test "$root/guide8/models/direct.onnx" "$root/guide8/models/memory.onnx" |
  python3 "$root/guide8/tests/compare.py"
