#!/usr/bin/env bash
set -eo pipefail
[[ $# == 2 && -s $2 ]] || { echo "Usage: replay.sh direct|memory|accepted FILE.bag";exit 2; }
bag=$(realpath "$2")
source "$(dirname "$0")/common.sh"
(( $(df -Pk "$HOME" | awk 'END{print $4}') > $(stat -c %s "$bag")/1024 + 524288 )) || { echo "Low disk space";exit 1; }
out=$(mktemp -d "$HOME/guide8-replay-XXXXXXXX")
echo "Output $out"
cd "$out"
exec > >(tee replay.log) 2>&1
printf '%s\n' "$bag" "$graph" "$cloud" "$odom" "$world" "$body" > inputs.txt
"$ws/devel/lib/diff_planner/guide8_shadow" --replay "$graph" "$policy" "$bag" "$cloud" "$odom" "$world" "$body"
cat summary.json
echo "bash \"$root/guide8/scripts/view.sh\" \"$out/view.bag\""
