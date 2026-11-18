#!/usr/bin/env bash
set -euo pipefail
bag_name=${1:?Dynamic01 or Dynamic03}
variant=${2:?baseline, 005, 010, or 020}
scan_limit=${3:-0}
case "$bag_name" in Dynamic01|Dynamic03) ;; *) exit 2;; esac
case "$variant" in baseline|005|010|020) ;; *) exit 2;; esac
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../..")
output_dir=${DMAP_RESULTS_ROOT:-$repo_root/runs}/$bag_name
mkdir -p "$output_dir"
source /opt/ros/noetic/setup.bash
source "$repo_root/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11320
export ROS_HOSTNAME=127.0.0.1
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
roscore -p 11320 >"$output_dir/${variant}_roscore.log" 2>&1 & core_pid=$!
for i in $(seq 1 50); do
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.2
done
rosparam load "$repo_root/catkin_ws/src/D-Map/config/${bag_name,,}_mid360.yaml" /DMap
rosparam set /DMap/map_res_min 0.1
rosparam set /DMap/map_res_init 5.0
rosparam set /DMap/full_ratio 0.9
rosparam set /DMap/depthmap_accuracy 1.0
rosparam set /DMap/sliding_en false
rosparam set /DMap/print_en false
rosparam set /DMap/log_map false
rosparam set /DMap/vis_en false
rosparam set /DMap/sync_map_stamp_en true
rosparam set /DMap/experiment_snapshot_en true
if [[ "$variant" == baseline ]]; then
  executable=$repo_root/catkin_ws/devel/lib/dmap/example
else
  executable=$repo_root/catkin_ws/src/D-Map/scripts/dmap_improved_exec.sh
  rosparam set /DMap/stale_remove_en true
  rosparam set /DMap/stale_check_range 10.0
  rosparam set /DMap/stale_depth_margin "0.${variant:1}"
  rosparam set /DMap/stale_miss_threshold 3
  rosparam set /DMap/stale_reset_seconds 5.0
fi
rosparam get /DMap >"$output_dir/${variant}_params.yaml"
"$executable" /demap_gridmap:=/dmap_gridmap >"$output_dir/${variant}_dmap.log" 2>&1 & map_pid=$!
for i in $(seq 1 60); do
  if rosnode list 2>/dev/null | grep -qx /test_dmap; then break; fi
  sleep 0.25
done
if ! kill -0 "$map_pid" 2>/dev/null; then
  echo "D-Map node failed: $output_dir/${variant}_dmap.log" >&2
  exit 1
fi
suffix=final
if [[ "$scan_limit" != 0 ]]; then suffix=smoke; fi
/usr/bin/python3 "$script_dir/feed_and_snapshot.py" \
  "$output_dir/canonical.bag" "$output_dir/${variant}_${suffix}.bag" --limit "$scan_limit" \
  >"$output_dir/${variant}_feed.log" 2>&1
echo "complete $bag_name $variant"
