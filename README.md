# Dynamic D-Map reproduction

This repository contains the original D-Map baseline, the experimental stale-voxel removal version, the MID-360 FAST-LIO2 pipeline used for Dynamic01 and Dynamic03, and the final occupied-map comparisons. The original LiDAR/IMU bags are transferred separately.

## Environment

- Ubuntu 20.04 or WSL Ubuntu 20.04 with ROS Noetic and `catkin_make`
- ROS packages and system dependencies for FAST-LIO2, Livox ROS driver, D-Map, PCL, and OctoMap
- Python 3 modules `rospy`, `rosbag`, and `yaml`

The repository includes the exact FAST-LIO2 and Livox ROS driver source snapshots used in the experiment. Install missing system/ROS dependencies with `rosdep` where available, then build both workspaces:

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths catkin_ws/src dmap_dynamic_ws/src --ignore-src -r -y
bash setup_workspaces.sh
```

Put the **original** MID-360 bags at `data/Dynamic01.bag` and `data/Dynamic03.bag`. Do not use the earlier derived benchmark bag. From the repository root, run:

```bash
bash experiments/final_maps/capture_lio.sh Dynamic01
bash experiments/final_maps/capture_lio.sh Dynamic03
bash experiments/final_maps/run_all.sh
```

Each capture plays the raw bag at 1.0× with `/clock` and records one canonical `/cloud_registered` and `/Odometry` stream. Each D-Map run then processes the same paired scans one by one, waiting for completion before sending the next scan. The four map runs per dataset are baseline, stale-depth margin 0.05 m, 0.10 m, and 0.20 m. All use occupied resolution 0.10 m, FOV depth 20 m, no sliding, and `log_map=false`. Results are written under the ignored `runs/` directory. The reference results from the original machine are in `reference_results/`.

To view reference maps in RViz:

```bash
bash experiments/final_maps/view_final.sh Dynamic01
bash experiments/final_maps/view_final.sh Dynamic03
```

To view a fresh run, set `DMAP_RESULTS_ROOT="$PWD/runs"` before the viewer command. RViz uses `camera_init` as its fixed frame and enables only the baseline map at startup. Toggle one `Margin` or `Baseline minus` display at a time.

Final voxel counts from the reference run:

| Dataset | Baseline | 0.05 m | 0.10 m | 0.20 m |
| --- | ---: | ---: | ---: | ---: |
| Dynamic01 occupied | 123,775 | 94,359 | 95,735 | 97,855 |
| Dynamic01 baseline-only | — | 29,416 | 28,040 | 25,920 |
| Dynamic03 occupied | 1,156,557 | 993,792 | 996,690 | 1,001,329 |
| Dynamic03 baseline-only | — | 162,765 | 159,867 | 155,228 |

The baseline-only map is the final set difference `B \ I_m`, not a cumulative deletion count. It shows stale-voxel candidates; it does not establish which voxels belong to real dynamic objects. Different hardware or scheduling can affect FAST-LIO2 output, so compare the canonical stream and final scan stamps when checking a laptop run.

See [experiment details](experiments/final_maps/README.md) and [source provenance](PROVENANCE.md).
