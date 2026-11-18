#!/usr/bin/env bash
set -euo pipefail
repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/noetic/setup.bash
(
  cd "$repo_root/catkin_ws"
  catkin_init_workspace src
  catkin_make -j2
)
source /opt/ros/noetic/setup.bash
(
  cd "$repo_root/dmap_dynamic_ws"
  catkin_init_workspace src
  catkin_make -j2
)
