#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=${1:-"$root/build/guide8"}
: "${ONNXRUNTIME_ROOT:?Missing ONNX Runtime SDK}"
(cd "$root/guide8/models" && sha256sum -c SHA256SUMS)
mkdir -p "$ws/src"
cd "$ws"
for p in Utils/quadrotor_msgs diff_planner/{plan_manage,traj_opt,plan_env,path_searching,traj_utils}; do
  link=src/${p##*/}
  if [[ ! -e $link ]]; then ln -s "$root/src/$p" "$link"; fi
  [[ $(readlink -f "$link") == "$root/src/$p" ]] || exit 1
done
catkin_make -j1 -DCATKIN_ENABLE_TESTING=OFF
