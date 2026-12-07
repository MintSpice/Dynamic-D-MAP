#!/usr/bin/env bash
set -euo pipefail
output_dir=$(realpath "${1:?prepared output directory}")
scan_limit=${2:-0}
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../..")
source /opt/ros/noetic/setup.bash
source "$repo_root/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11341
export ROS_HOSTNAME=127.0.0.1
export ROS_IP=127.0.0.1
export ROS_HOME="$output_dir/ros_home"
export ROS_LOG_DIR="$output_dir/ros_logs"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
suffix=final
if [[ "$scan_limit" != 0 ]]; then suffix=smoke; fi
if [[ -e "$output_dir/baseline_${suffix}.bag" ]]; then
  echo "Refusing to replace an existing result" >&2
  exit 1
fi
# Do not connect to or shut down another user's master.
if rosparam list >/dev/null 2>&1; then
  echo "Port 11341 already has a ROS master; choose a free port" >&2
  exit 1
fi
core_pid=''
map_pid=''
cleanup() {
  for pid in "$map_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
  done
  for pid in "$map_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
roscore -p 11341 >"$output_dir/${suffix}_roscore.log" 2>&1 & core_pid=$!
ready=false
for i in $(seq 1 60); do
  if rosparam list >/dev/null 2>&1; then ready=true; break; fi
  if ! kill -0 "$core_pid" 2>/dev/null; then break; fi
  sleep 0.2
done
if [[ "$ready" != true ]]; then
  echo "ROS master failed; inspect ${suffix}_roscore.log" >&2
  exit 1
fi
rosparam load "$output_dir/baseline_params.yaml" /DMap
rosparam set /DMap/log_name "$output_dir/${suffix}_timing"
executable="$repo_root/catkin_ws/devel/lib/dmap/example"
rosparam get /DMap >"$output_dir/${suffix}_effective_params.yaml"
sha256sum "$executable" "$repo_root/catkin_ws/devel/lib/libdmap_lib.so" \
  >"$output_dir/${suffix}_binary_sha256.txt"
ldd "$executable" >"$output_dir/${suffix}_linked_libraries.txt"
if ! rg -F "libdmap_lib.so => $repo_root/catkin_ws/devel/lib/libdmap_lib.so" \
    "$output_dir/${suffix}_linked_libraries.txt" >/dev/null; then
  echo "Unexpected D-Map library; inspect ${suffix}_linked_libraries.txt" >&2
  exit 1
fi
"$executable" /demap_gridmap:=/dmap_gridmap >"$output_dir/${suffix}_dmap.log" 2>&1 & map_pid=$!
ready=false
for i in $(seq 1 60); do
  if rosnode list 2>/dev/null | rg -qx /test_dmap; then ready=true; break; fi
  if ! kill -0 "$map_pid" 2>/dev/null; then break; fi
  sleep 0.25
done
if [[ "$ready" != true ]]; then
  echo "D-Map failed; inspect ${suffix}_dmap.log" >&2
  exit 1
fi
/usr/bin/python3 "$repo_root/experiments/final_maps/feed_and_snapshot.py" \
  "$output_dir/canonical.bag" "$output_dir/baseline_${suffix}.bag" --limit "$scan_limit" \
  >"$output_dir/${suffix}_feed.log" 2>&1
echo "Original D-Map ${suffix} complete: $output_dir/baseline_${suffix}.bag"
