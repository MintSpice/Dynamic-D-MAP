#!/usr/bin/env bash
# Start the prepared AV2 20 m / 0.20 m / weighted-score 3.0 experiment.
# The detached batch maps once, exports occupied voxels, validates the export,
# and evaluates every GT point. It stops immediately on a new kernel OOM kill.
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd -- "$script_dir/../.." && pwd)
experiment="$repo_root/runs/av2_weighted_range20_margin020_score3_20261127_002"

if [[ ! -f "$experiment/experiment_manifest.json" ]]; then
  echo "Prepared experiment manifest is missing: $experiment" >&2
  exit 1
fi
if [[ -e "$experiment/batch.log" || -e "$experiment/run_status.json" ||
      -e "$experiment/oom_stop.json" || -e "$experiment/range_20_score_3p0" ]]; then
  echo "This experiment was already started; refusing to launch a second mapper." >&2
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
  /usr/bin/python3 "$script_dir/run_score3_batch_v2.py" "$experiment" \
  >"$experiment/batch.log" 2>&1 </dev/null &
pid=$!
printf '%s\n' "$pid" >"$experiment/launcher_pid.txt"
echo "Started AV2 weighted-score 3.0 batch (PID $pid)."
echo "Status: $experiment/run_status.json"
echo "Log:    $experiment/batch.log"
echo "Result: $experiment/evaluation/metrics.csv"
