#!/usr/bin/env bash
# Ensure the experimental executable loads its matching libdmap_lib.so.
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(realpath "$script_dir/../../../..")
export LD_LIBRARY_PATH="$repo_root/dmap_dynamic_ws/devel/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$repo_root/dmap_dynamic_ws/devel/lib/dmap/example" "$@"
