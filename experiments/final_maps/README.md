# Final occupied-map experiment

`capture_lio.sh` records one FAST-LIO2 output stream per raw dataset. `run_map.sh` replays the paired registered clouds and odometry through one D-Map process, acknowledging every scan. `run_all.sh` runs baseline and margins 0.05, 0.10, and 0.20 m sequentially, then computes final voxel-set differences.

The experimental variants change only `stale_depth_margin`. The common settings are occupied resolution 0.10 m, FOV depth 20 m, check range 10 m, three valid misses, 5 s count reset, no sliding, and `log_map=false`. No RViz runs while maps are constructed.

`runs/Dynamic01` and `runs/Dynamic03` contain fresh outputs. `reference_results` holds the earlier completed run. For each dataset, `baseline_final` is the baseline occupied map `B`; `005_final`, `010_final`, and `020_final` are improved occupied maps `I_m`. The `*_baseline_minus_improved` files are `B \ I_m`. Map files are provided as single-message ROS bags and binary PCDs. `final_comparison.csv` and `.json` contain exact final set sizes and scan stamps.

From the repository root:

```bash
bash experiments/final_maps/capture_lio.sh Dynamic01
bash experiments/final_maps/capture_lio.sh Dynamic03
bash experiments/final_maps/run_all.sh
bash experiments/final_maps/view_final.sh Dynamic01
```

The viewer publishes seven latched map topics in RViz with fixed frame `camera_init`. Only baseline is enabled initially. Turn on one map at a time to reduce RViz memory use. Set `DMAP_RESULTS_ROOT="$PWD/runs"` to view a fresh run.
