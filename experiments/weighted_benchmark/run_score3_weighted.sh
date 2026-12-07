#!/usr/bin/env bash
# Run one weighted mapper using an explicitly matching executable/library pair.
# Args: input output threshold range port executable library margin weighted_devel.
set -euo pipefail
input_dir=$(realpath "${1:?prepared baseline input directory}")
output_dir=$(realpath -m "${2:?new variant output directory}")
threshold=${3:?positive weighted score threshold}
check_range=${4:?positive check range}
master_port=${5:-11343}
case "$master_port" in 11343|11344) ;; *) echo 'Unexpected experiment ROS port' >&2; exit 2;; esac
margin=${8:?positive depth margin}
/usr/bin/python3 - "$threshold" "$check_range" "$margin" <<'PARAMETERS'
import math, sys
for value in map(float, sys.argv[1:]):
    if not math.isfinite(value) or value <= 0:
        raise ValueError('Score threshold, range and margin must be finite and positive')
PARAMETERS
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../..")
executable=$(realpath "${6:?weighted occupied-only executable}")
library=$(realpath "${7:?weighted core library}")
weighted_devel=$(realpath "${9:?weighted devel directory}")
if [[ "$library" != "$weighted_devel/lib/libdmap_lib.so" ]]; then echo "Mismatched weighted devel/library" >&2; exit 2; fi
if [[ ! -x "$executable" ]]; then echo "Mapper executable missing: $executable" >&2; exit 2; fi
source /opt/ros/noetic/setup.bash
source "$weighted_devel/setup.bash"
export LD_LIBRARY_PATH="$weighted_devel/lib:/opt/ros/noetic/lib"
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export ROS_MASTER_URI="http://127.0.0.1:$master_port"
export ROS_HOSTNAME=127.0.0.1
export ROS_IP=127.0.0.1
export ROS_HOME="$output_dir/ros_home"
export ROS_LOG_DIR="$output_dir/ros_logs"
if [[ -e "$output_dir/dynamic_final.bag" || -e "$output_dir/params.yaml" ]]; then
  echo "Refusing to replace an existing variant: $output_dir" >&2
  exit 1
fi
mkdir -p "$output_dir" "$ROS_HOME" "$ROS_LOG_DIR"
/usr/bin/python3 - "$input_dir" "$output_dir" "$threshold" "$check_range" "$margin" <<'PY'
import sys
from pathlib import Path
import yaml
source, dest = Path(sys.argv[1]), Path(sys.argv[2])
params = yaml.safe_load((source / 'baseline_params.yaml').read_text())
params.pop('stale_miss_threshold', None)
params.update({'stale_remove_en': True, 'stale_depth_margin': float(sys.argv[5]),
               'stale_score_threshold': float(sys.argv[3]), 'stale_check_range': float(sys.argv[4]),
               'stale_reset_seconds': 5.0, 'sliding_thres': 10.0,
               'log_name': str(dest / 'timing')})
(dest / 'params.yaml').write_text(yaml.safe_dump(params, sort_keys=True))
PY
if rosparam list >/dev/null 2>&1; then
  echo "Port $master_port already has a ROS master; refusing to use it" >&2
  exit 1
fi
core_pid=''; map_pid=''
cleanup() {
  for pid in "$map_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
  done
  for pid in "$map_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
roscore -p "$master_port" >"$output_dir/roscore.log" 2>&1 & core_pid=$!
ready=false
for i in $(seq 1 60); do
  if rosparam list >/dev/null 2>&1; then ready=true; break; fi
  if ! kill -0 "$core_pid" 2>/dev/null; then break; fi
  sleep 0.2
done
if [[ "$ready" != true ]]; then echo 'ROS master failed' >&2; exit 1; fi
rosparam set /use_sim_time false
rosparam load "$output_dir/params.yaml" /DMap
rosparam get /DMap >"$output_dir/effective_params.yaml"
sha256sum "$executable" "$library" \
  >"$output_dir/binary_sha256.txt"
ldd "$executable" >"$output_dir/linked_libraries.txt"
if ! grep -F "libdmap_lib.so => $library " \
    "$output_dir/linked_libraries.txt" >/dev/null; then
  echo 'Incorrect dynamic library resolved' >&2; exit 1
fi
"$executable" /demap_gridmap:=/dmap_gridmap >"$output_dir/dmap.log" 2>&1 & map_pid=$!
ready=false
for i in $(seq 1 60); do
  if rosnode list 2>/dev/null | grep -Fxq /test_dmap; then ready=true; break; fi
  if ! kill -0 "$map_pid" 2>/dev/null; then break; fi
  sleep 0.25
done
if [[ "$ready" != true ]]; then echo 'Dynamic D-Map failed to start' >&2; exit 1; fi
echo "Running Dynamic D-Map: margin=${margin}m, range=${check_range}m, score_threshold=$threshold"
/usr/bin/python3 "$repo_root/experiments/final_maps/feed_and_snapshot.py" \
  "$input_dir/canonical.bag" "$output_dir/dynamic_final.bag" \
  >"$output_dir/feed.log" 2>&1
echo "Completed range=${check_range}m score_threshold=$threshold margin=${margin}m: $output_dir/dynamic_final.bag"
