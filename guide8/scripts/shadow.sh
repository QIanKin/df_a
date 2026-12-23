#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
exec roslaunch diff_planner guide8_shadow.launch "model:=$graph" "policy:=$policy" "cloud:=$cloud" "odom:=$odom" "world:=$world" "body:=$body" "raw:=$raw" "calibration:=$cal"
