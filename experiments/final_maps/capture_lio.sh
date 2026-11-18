#!/usr/bin/env bash
set -euo pipefail
bag_name=${1:?Dynamic01 or Dynamic03}
case "$bag_name" in Dynamic01|Dynamic03) ;; *) exit 2;; esac
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../..")
output_dir=${DMAP_RESULTS_ROOT:-$repo_root/runs}/$bag_name
mkdir -p "$output_dir"
source /opt/ros/noetic/setup.bash
source "$repo_root/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11319
export ROS_HOSTNAME=127.0.0.1
core_pid=''; lio_pid=''; record_pid=''
cleanup() {
  for pid in "$record_pid" "$lio_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
  done
  for pid in "$record_pid" "$lio_pid" "$core_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
roscore -p 11319 >"$output_dir/roscore.log" 2>&1 & core_pid=$!
for i in $(seq 1 50); do
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.2
done
rosparam set /use_sim_time true
roslaunch dmap FastLIO_dynamic01_diagnostic.launch \
  lid_topic:=/livox/mid360/lidar imu_topic:=/livox/mid360/imu \
  scan_line:=4 'extrinsic_T:=[-0.011, -0.02329, 0.04412]' \
  acc_cov:=0.00013161555762387328 gyr_cov:=1.7568284974593294e-06 \
  b_acc_cov:=1.1153973201903431e-07 b_gyr_cov:=2.7067351148688658e-09 \
  >"$output_dir/fastlio.log" 2>&1 & lio_pid=$!
for i in $(seq 1 80); do
  if rosnode list 2>/dev/null | grep -qx /laserMapping; then break; fi
  sleep 0.25
done
rosparam get /mapping >"$output_dir/mapping_params.yaml"
rosbag record -O "$output_dir/canonical.bag" /cloud_registered /Odometry \
  >"$output_dir/record.log" 2>&1 & record_pid=$!
sleep 2
rosbag play --clock -r 1.0 "$repo_root/data/$bag_name.bag" \
  --topics /livox/mid360/lidar /livox/mid360/imu \
  >"$output_dir/play.log" 2>&1
sleep 4
kill -INT "$record_pid"
wait "$record_pid" || true
record_pid=''
rosbag info "$output_dir/canonical.bag" >"$output_dir/canonical_info.txt"
echo "capture complete $bag_name"
