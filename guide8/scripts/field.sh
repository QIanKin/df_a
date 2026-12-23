#!/usr/bin/env bash
# ROS1 ground-only diagnostics. Do not start sensors, control or playback.
set -eo pipefail
case "${1:-check}" in check|record) ;; *) echo "Use check or record"; exit 2;; esac
echo "CPU $(uname -m)  ROS ${ROS_DISTRO:-unset}"
head -2 /etc/os-release
df -h "$HOME"
if [[ -z ${ROS_DISTRO:-} && -f /opt/ros/noetic/setup.bash ]];then source /opt/ros/noetic/setup.bash; fi
if [[ ${ROS_VERSION:-} != 1 ]] || ! command -v rostopic >/dev/null;then echo 'Need the aircraft ROS 1 terminal. Check ROS version and setup.';exit 1;fi
set -u
echo "ROS $ROS_DISTRO"
out=$(mktemp -d "$HOME/guide8-field-XXXXXXXX")
echo "Output $out"
exec > >(tee "$out/check.log") 2>&1
echo "Architecture $(uname -m) ROS $ROS_DISTRO"
if ! timeout 10 rostopic list -v > "$out/topics.txt";then echo 'ROS master unavailable. Check the vendor ROS terminal.';exit 1;fi
awk '/^Published topics:/{p=1;next}/^Subscribed topics:/{p=0}p&&/PointCloud2|CustomMsg|Odometry|sensor_msgs\/Imu|TFMessage/{print}' "$out/topics.txt"
raw=${GUIDE8_RAW:-/livox/lidar}
cloud=${GUIDE8_CLOUD:-/laserMapping/cloud_registered}
odom=${GUIDE8_ODOM:-/laserMapping/odometry}
for cmd in rosbag rosparam;do command -v "$cmd";done
if [[ -f /etc/nv_tegra_release ]];then head -1 /etc/nv_tegra_release;fi
sdk=${ONNXRUNTIME_ROOT:-$HOME/onnxruntime}
if [[ ! -e "$sdk/lib/libonnxruntime.so" && ! -e "$sdk/lib/libonnxruntime.so.1" ]];then echo "SDK missing; recording still available";fi
if [[ ${1:-check} == check ]];then
  for t in "$cloud" "$odom";do
    expected=sensor_msgs/PointCloud2
    if [[ $t == "$odom" ]];then expected=nav_msgs/Odometry;fi
    echo "$t expected $expected"
    [[ $(timeout 5 rostopic type "$t") == "$expected" ]] || exit 1
    timeout 8 rostopic echo -n 1 "$t/header"
  done
  case "$(timeout 5 rostopic type "$raw" 2>/dev/null || true)" in
    livox_ros_driver2/CustomMsg|livox_ros_driver/CustomMsg) echo "$raw CustomMsg detected";;
    *) echo "No Livox CustomMsg on $raw. Coverage UNKNOWN."; [[ -z ${GUIDE8_CAL:-} ]] || exit 1;;
  esac
  echo CHECK_DONE; exit 0
fi
shift
if (( $# == 0 ));then set -- "$raw" /livox/imu /mavros/imu/data "$cloud" "$odom" /tf /tf_static;fi
topics=()
for t in "$@";do
 [[ "$t" =~ ^/[a-zA-Z0-9_/]+$ ]] || exit 2
 if awk -v t="$t" '/^Published topics:/{p=1}/^Subscribed topics:/{p=0}p&&$2==t&&$3~/^\[(sensor_msgs\/(PointCloud2|Imu)|nav_msgs\/Odometry|livox_ros_driver2?\/CustomMsg|tf2_msgs\/TFMessage)\]$/{ok=1}END{exit !ok}' "$out/topics.txt";then topics+=("$t");else echo "Skipped $t";fi
done
(( ${#topics[@]} )) || { echo "No supported published topics";exit 1; }
(( $(df -Pk "$HOME"|awk 'END{print $4}') > 3145728 )) || { echo 'Need 3 GiB free';exit 1; }
if [[ $(timeout 5 rosparam get /use_sim_time 2>/dev/null || true) == true ]];then echo "Simulation clock enabled. Stop and verify the ROS master.";exit 1;fi
printf 'Recording %s\n' "${topics[@]}"
cd "$out"
# Stop at 30 seconds or approx. 512 MiB. Wall-clock guard in case of stalled streams.
rc=0
timeout -k 12s -s INT 40s rosbag record --duration=30 --size=512 -O sample.bag "${topics[@]}" || rc=$?
if [[ ! -s sample.bag ]];then echo "No finalized bag. Exit $rc";exit 1;fi
rosbag info sample.bag | tee info.txt
echo "Check nonzero counts for all expected inputs. File: $out/sample.bag"
