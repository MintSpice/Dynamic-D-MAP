#!/usr/bin/env bash
# One terminal command starts the prepared three-dataset weighted sweep.
# The existing AV2 map is reused; all three new maps run one at a time.
set -euo pipefail
set -C

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd -- "$script_dir/../.." && pwd)
experiment="$repo_root/runs/weighted25_cross_dataset_20261202_001"

if [[ ! -f "$experiment/experiment_manifest.json" ]]; then
  echo "Prepared experiment manifest is missing: $experiment" >&2
  exit 1
fi
if [[ -e "$experiment/batch.log" || -e "$experiment/run_status.json" ||
      -e "$experiment/oom_stop.json" ]]; then
  echo "This experiment was already started; refusing a second run." >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export ROS_MASTER_URI=http://127.0.0.1:11343
if rosparam list >/dev/null 2>&1; then
  echo "ROS master port 11343 is already in use; refusing to start." >&2
  exit 1
fi

cd -- "$repo_root"
nohup /usr/bin/python3 "$repo_root/experiments/kitti_benchmark/stop_on_oom.py" \
  --report "$experiment/oom_stop.json" -- \
  /usr/bin/python3 "$script_dir/run_weighted25_all.py" "$experiment" \
  >"$experiment/batch.log" 2>&1 </dev/null &
pid=$!
printf '%s\n' "$pid" >"$experiment/launcher_pid.txt"
echo "Started sequential weighted-2.5 experiments (PID $pid)."
echo "Status: $experiment/run_status.json"
echo "Log: $experiment/batch.log"
echo "Comparison: $experiment/comparison/equal_dataset_means.csv"
