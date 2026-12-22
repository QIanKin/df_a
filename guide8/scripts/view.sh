#!/usr/bin/env bash
set -eo pipefail
if [[ -z ${ROS_DISTRO:-} ]];then source /opt/ros/noetic/setup.bash;fi
dir=$(cd "$(dirname "$0")/../rviz" && pwd)
cloud=${GUIDE8_CLOUD:-/laserMapping/cloud_registered}
world=${GUIDE8_WORLD:-camera_init}
[[ $world =~ ^[a-zA-Z0-9_/]+$ && $cloud =~ ^/[a-zA-Z0-9_/]+$ ]] || exit 2
cfg=$(mktemp --suffix=.rviz)
trap 'rm -f "$cfg"' EXIT
if (( $# ));then
  [[ $# == 1 && -s $1 && ${1##*/} == view.bag ]] || exit 2
  cloud=/guide8_replay/cloud
  unset ROS_HOSTNAME
  port=$(python3 -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
  export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:$port
fi
sed "s|camera_init|$world|;s|/laserMapping/cloud_registered|$cloud|" "$dir/guide8.rviz" > "$cfg"
if (( $# ));then
  roslaunch -p "$port" "$dir/replay.launch" "bag:=$(realpath "$1")" "config:=$cfg"
else
  rviz -d "$cfg"
fi
