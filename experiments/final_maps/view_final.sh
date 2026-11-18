#!/usr/bin/env bash
set -euo pipefail
bag_name=${1:?Dynamic01 or Dynamic03}
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../..")
export DMAP_RESULTS_ROOT=${DMAP_RESULTS_ROOT:-$repo_root/reference_results}
source /opt/ros/noetic/setup.bash
source "$repo_root/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11321
export ROS_HOSTNAME=127.0.0.1
core_pid=''; publisher_pid=''
cleanup() {
  for pid in "$publisher_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
  done
  for pid in "$publisher_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
roscore -p 11321 >/tmp/dmap_final_view_roscore.log 2>&1 & core_pid=$!
for i in $(seq 1 50); do
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.2
done
/usr/bin/python3 "$script_dir/show_saved_maps.py" "$bag_name" & publisher_pid=$!
rviz -d "$script_dir/final_maps.rviz"
