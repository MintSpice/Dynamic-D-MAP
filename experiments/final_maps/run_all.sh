#!/usr/bin/env bash
set -euo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/noetic/setup.bash
for bag_name in Dynamic01 Dynamic03; do
  for variant in baseline 005 010 020; do
    echo "starting $bag_name $variant $(date -Is)"
    bash "$script_dir/run_map.sh" "$bag_name" "$variant"
  done
  /usr/bin/python3 "$script_dir/compare_final.py" "$bag_name"
done
