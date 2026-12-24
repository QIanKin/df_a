#!/usr/bin/env bash
# Ubuntu host. Uses the local Noetic image only for decoding ROS messages.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
usb=$(realpath -e "${1:-/media/$USER/UBUNTU 20_0}")
old=$(realpath -e "${2:-$HOME/下载/Real10}")
parent=${3:-$HOME/下载/Real11}
mkdir -p "$parent"
out=$(mktemp -d "$(realpath "$parent")/audit.XXXXXXXX")
echo "$out"
exec > >(tee "$out/run.log") 2>&1
cd "$out"
export OPENBLAS_NUM_THREADS=1
python3 -B "$root/guide8/tests/real11.py"
for f in sample sample1; do
  # Select the newest complete Direct replay and matching Real-10 snapshot set.
  python3 - "$old" "$usb/$f.bag" <<'SELECT'
import csv
import hashlib
import json
import shutil
import sys
from pathlib import Path

base, bag = map(Path, sys.argv[1:])
digest = hashlib.sha256()
with bag.open('rb') as stream:
    for chunk in iter(lambda: stream.read(1024*1024), b''):
        digest.update(chunk)
def newest(pattern):
    return sorted(base.glob(pattern), key=lambda p:p.stat().st_mtime_ns, reverse=True)

for manifest in newest(bag.stem+'/real10.*/inputs.sha256'):
    folder = manifest.parent
    paths = [Path(str(i)+'-'+arm)/'trajectory.csv' for i in (25,100,195) for arm in 'ABC']
    if not all((folder/path).is_file() for path in paths+[Path('comparison.csv'),Path('summary.json')]):
        continue
    if not manifest.read_text().startswith(digest.hexdigest()+' '):
        continue
    with (folder/'comparison.csv').open() as stream:
        stamps = {row['stamp_ns'] for row in csv.DictReader(stream)}
    if len(stamps)==3:
        break
else:
    sys.exit('Missing complete Real-10 trajectories for '+bag.name)

for points in newest('guide8-replay-*/points.csv'):
    replay = points.parent
    if not (replay/'summary.json').is_file() or not (replay/'inputs.txt').is_file():
        continue
    stats = json.loads((replay/'summary.json').read_text())
    if stats.get('policy')!='direct' or stats.get('invalid_packets')!=0 or not stats.get('frames_with_rays'):
        continue
    if Path((replay/'inputs.txt').read_text().splitlines()[0]).name!=bag.name:
        continue
    with points.open() as stream:
        if stamps.issubset({row['stamp_ns'] for row in csv.DictReader(stream)}):
            break
else:
    sys.exit('Missing synchronized Direct replay for '+bag.name)
print(bag.name, replay, folder)
shutil.copyfile(points,bag.stem+'.csv')
for path in paths:
    dest=Path(bag.stem)/path
    dest.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(folder/path,dest)
SELECT
  sha256sum "$usb/$f.bag" "$f.csv" "$f"/*/trajectory.csv >>inputs.sha256
done
git -C "$root" rev-parse HEAD >revision.txt
sha256sum "$root"/guide8/scripts/real11* "$root"/src/realflight_modules/faster-lio/config/mid360.yaml >>inputs.sha256
docker run --rm --network none --cpus 1 --memory 2550m -u "$(id -u):$(id -g)" -e HOME=/tmp \
 -v "$root:/repo:ro" -v "$out:/results" -v "$usb:/usb:ro" --entrypoint /bin/bash df-a-noetic-sim:uid1000-gid1000 \
 -ec 'source /opt/ros/noetic/setup.bash;cd /results;python3 -B /repo/guide8/scripts/real11_extract.py /usb/sample.bag /usb/sample1.bag'
python3 -B "$root/guide8/scripts/real11.py"
echo "Done $out/summary.json"
