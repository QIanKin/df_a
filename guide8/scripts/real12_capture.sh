#!/usr/bin/env bash
# No flight/control commands. Run from the aircraft ROS 1 environment.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/noetic/setup.bash
unset GUIDE8_RAW GUIDE8_ODOM GUIDE8_CLOUD
export GUIDE8_CAL=required
if [[ ${1:-} == verify ]]; then
  rosbag info --yaml "$2" | python3 -c '
import sys,yaml
data=yaml.safe_load(sys.stdin)
counts={t["topic"]:t["messages"] for t in data["topics"]}
print("duration",data["duration"],counts)
if data["duration"]<25 or min(counts.get(k,0) for k in ("/livox/lidar","/laserMapping/cloud_registered","/laserMapping/odometry"))<220:
    sys.exit("录制不足，请保留本次记录并重录")'
  exit
fi
case ${1:-} in
  check) bash "$here/field.sh" check;exit;;
  clear|center|left|right|shift) scene=$1;;
  *) echo '用法 bash real12_capture.sh check 或 clear / center / left / right / shift';exit 2;;
esac
read -rp '已固定机身、拆桨、隔离电机动力且场内无人，输入 YES 继续 ' answer
[[ $answer == YES ]] || exit 1
read -rp '定位原点离地高度（厘米，无法确认填 unknown） ' height
[[ $height == unknown || $height =~ ^[0-9]+([.][0-9]+)?$ ]] || exit 2
read -rp '记录支架位置、桨保状态、箱体前沿距离/横向偏移/高度，单位厘米 ' notes
base="$HOME/Real12"
mkdir -p "$base"
run=$(mktemp -d "$base/$scene.XXXXXXXX")
echo "存放目录 $run"
exec > >(tee "$run/session.log") 2>&1
printf '%s\n' "$height" >"$run/height_cm.txt"
printf '%s\n' "$notes" >"$run/notes.txt"
bash "$here/field.sh" check
echo '5 秒后开始，保持场景静止'
sleep 5
bash "$here/field.sh" record | tee "$run/record.log"
src=$(sed -n 's/^Output //p' "$run/record.log" | head -1)
[[ $src == "$HOME"/guide8-field-* && -s "$src/sample.bag" ]]
cp "$src"/{check.log,topics.txt,info.txt} "$run/"
ln "$src/sample.bag" "$run/sample.bag" || cp "$src/sample.bag" "$run/"
bash "$here/real12_capture.sh" verify "$run/sample.bag"
(cd "$run" && sha256sum sample.bag height_cm.txt notes.txt >SHA256SUMS)
echo "REAL12_OK $run"
