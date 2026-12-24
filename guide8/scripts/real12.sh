#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
s="$root/guide8/scripts"
src=$(realpath -e "${1:-/media/$USER/UBUNTU 20_0/Real12}")
parent="$HOME/下载/Real12"
mkdir -p "$parent"
out=$(mktemp -d "$parent/audit.XXXXXXXX")
echo "$out"
exec > >(tee "$out/run.log") 2>&1
cd "$out"
export OPENBLAS_NUM_THREADS=1
mkdir refs
python3 -B "$s/../tests/real11.py"
python3 -B "$s/../tests/real12.py"
git -C "$root" rev-parse HEAD >revision.txt
sha256sum "$s"/real1{0,1,2}*.* "$root/src/realflight_modules/faster-lio/config/mid360.yaml" >inputs.sha256
sdk=${ONNXRUNTIME_ROOT:-$parent/runtime/sdk}
ws=${GUIDE8_WS:-$parent/runtime/ws}
[[ ( -s "$sdk/lib/libonnxruntime.so" || -s "$sdk/lib/libonnxruntime.so.1" ) && -x "$ws/devel/lib/diff_planner/guide8_field_offline" ]] || { echo '缺少本地 Noetic 工作区或 ONNX SDK';exit 1; }
docker_args=(run --rm --network none --cpus 1 --memory 2550m -u "$(id -u):$(id -g)" -e HOME=/tmp -e ONNXRUNTIME_ROOT=/sdk -e GUIDE8_WS=/workspace -v "$root:/repo:ro" -v "$sdk:/sdk:ro" -v "$ws:/workspace:ro" -v "$out:/results" -v "$src:/data:ro" --entrypoint /bin/bash df-a-noetic-sim:uid1000-gid1000)
scenes=()
shopt -s nullglob
for name in clear shift center left right;do
  files=("$src/$name."*/SHA256SUMS)
  if (( ! ${#files[@]} ));then
    if [[ $name == clear || $name == shift ]];then echo "缺少 $name";exit 1;fi
    echo "未采集 $name，跳过";continue
  fi
  file=$(printf '%s\n' "${files[@]}"|sort|tail -1)
  if (( ${#files[@]}!=1 )); then echo "存在多份 $name，请只拷贝一份有效目录";exit 1;fi
  path=$(dirname "$file")
  (cd "$path";sha256sum -c SHA256SUMS)
  cp "$path/height_cm.txt" "$name.height"
  cp "$path/notes.txt" "$name.notes"
  cp "$file" "$name.sha256"
  docker "${docker_args[@]}" -ec 'source /opt/ros/noetic/setup.bash;cd /results;ln -s "/data/$1/sample.bag" "$2.bag";python3 -B /repo/guide8/scripts/real11_extract.py "$2.bag"' _ "$(basename "$path")" "$name"
  scenes+=("$name")
done
python3 -B "$s/real12.py" prepare
for name in "${scenes[@]}";do
  docker "${docker_args[@]}" -ec 'export GUIDE8_REAL12_FLOOR_FILE=/results/$1.floor;bash /repo/guide8/scripts/real10.sh "/results/$1.bag" /results/lab.cal "/results/$1" 25 100 195' _ "$name"
done
python3 -B "$s/real12.py" summarize
echo "REAL12_DONE $out/summary.json"
