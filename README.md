# Dynamic D-Map reproduction

This repository contains the original D-Map baseline, the experimental stale-voxel removal version, the MID-360 FAST-LIO2 pipeline used for Dynamic01 and Dynamic03, and the final occupied-map comparisons. The original LiDAR/IMU bags are transferred separately.

## Dataset sources and downloads

### M3DGR: original Dynamic0X bags

The original `Dynamic01.bag`, `Dynamic02.bag`, and `Dynamic03.bag` come from
[M3DGR](https://github.com/sjtuyinjie/M3DGR). Download the matching sequence from
the official [dataset sequence list](https://github.com/sjtuyinjie/M3DGR#5-dataset-sequences)
or [project website](https://sjtuyinjie.github.io/M3DGR-website/).
The final reference comparison in this repository uses **Dynamic01 and Dynamic03**.

| Sequence | Original input | Topics used for mapping | Reference FAST-LIO2 scans |
| --- | --- | --- | ---: |
| Dynamic01 | `Dynamic01.bag` | `/livox/mid360/lidar`, `/livox/mid360/imu` | 1,748 |
| Dynamic03 | `Dynamic03.bag` | `/livox/mid360/lidar`, `/livox/mid360/imu` | 2,843 |

The RGB preview uses `/camera/color/image_raw/compressed` from the same original
bag. Place the original bags under `data/` and use
[`capture_lio.sh`](experiments/final_maps/capture_lio.sh) to create
`/cloud_registered` and `/Odometry` canonical inputs. The scan counts above are
from the archived reference capture; a new FAST-LIO2 capture can differ.

### DynamicMap_Benchmark: KITTI, AV2, and Semindoor

The benchmark map experiments use the prepared PCD datasets from
[KTH-RPL/DynamicMap_Benchmark](https://github.com/KTH-RPL/DynamicMap_Benchmark).
Use its [data documentation](https://kth-rpl.github.io/DynamicMap_Benchmark/data/)
and [Zenodo v2 dataset release (DOI: 10.5281/zenodo.10886629)](https://zenodo.org/records/10886629)
to obtain the same benchmark packages.

| Experiment dataset | Download archive | PCD frame range used (inclusive) | Scans |
| --- | --- | --- | ---: |
| KITTI00 | [`00.zip`](https://zenodo.org/records/10886629/files/00.zip?download=1) | `004390.pcd`–`004530.pcd` | 141 |
| KITTI05 | [`05.zip`](https://zenodo.org/records/10886629/files/05.zip?download=1) | `002350.pcd`–`002670.pcd` | 321 |
| AV2 | [`av2.zip`](https://zenodo.org/records/10886629/files/av2.zip?download=1) | `000000.pcd`–`000574.pcd` | 575 |
| Semindoor | [`semindoor.zip`](https://zenodo.org/records/10886629/files/semindoor.zip?download=1) | `000000.pcd`–`000959.pcd` | 960 |

These inputs consist of `pcd/*.pcd` and a separate `gt_cloud.pcd`.
They are converted into a paired canonical bag by
[`prepare_pcd.py`](experiments/kitti_benchmark/prepare_pcd.py):
world-frame XYZ is preserved, the PCD `VIEWPOINT` supplies the pose, and synthetic
10 Hz timestamps follow the frame indices. These are replay timestamps, not
recovered sensor timestamps. Input intensity is set to zero; GT is used only for
evaluation.

Original bags, benchmark PCD/GT inputs, and generated canonical bags are not
included in this repository. Download them again from the sources above.
The source code and archived reference maps are stored separately from these
external inputs.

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

## Ray-length weighted stale removal (2026-11-26)

The Dynamic D-Map source now accumulates a free-evidence **score** instead of an
integer miss count. After the existing actual-ray intersection and background
depth/margin checks pass, each voxel receives at most one weight per scan:
`weight = actual ray length inside the voxel / maximum chord length in that direction`.
For a cube with side `s` and a unit ray direction `d` in world coordinates,
`maximum chord length = s / max(abs(d.x), abs(d.y), abs(d.z))`.
The original hit reset, range gate, and inactivity timeout remain in effect.

Use the positive real-valued ROS parameter `stale_score_threshold` (default `3.0`).
The legacy `stale_miss_threshold` key is accepted with a warning and interpreted
as a score threshold; it does not select the old count algorithm. The new key
takes precedence. A malformed explicit threshold disables stale removal.
The diagnostic API is now `GetMissScore()`. Previous count expressions are kept
as comments next to the changed implementation.

The change was built separately under
`runs/ray_length_weight_change_20261126_001/{build,devel}`. That directory also
contains pre-change source copies and validation logs. The existing
`catkin_ws/devel`, `dmap_dynamic_ws/devel`, and occupied-only snapshot binaries
were preserved for earlier experiments. Rebuilding the normal Dynamic workspace
will replace its old count binaries with the new weighted implementation.

The historical benchmark runners and evaluators still expect integer counts and
pin the old library location. They have not been migrated to score experiments.
Do not combine a weighted executable with the old library, or use the old
occupied-only executable with the new library: the configuration and score APIs
changed. A weighted occupied-only executable must be compiled against the new
headers and linked to its matching library before new benchmark runs.
