#!/usr/bin/env python3
"""Supplement a validated sweep with each method's own spatial inspection ROI.

Denominators differ between ranges. Use the fixed-scope sweep results when
comparing different ranges. This is a distance ROI, not an actual ray-test mask.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import evaluate_native_roi as native
from evaluate_range_sweep import aggregate_gt, score_scope


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evaluation', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    source_path = args.evaluation / 'metrics.json'
    report = json.loads(source_path.read_text())
    protocol, source = report['protocol'], report['source']
    gt_path = Path(source['gt_pcd'])
    if native.sha256(gt_path) != source['gt_sha256']:
        raise ValueError('GT changed since the validated sweep evaluation')
    origin = np.asarray(protocol['grid_origin_float32'], dtype=np.float32)
    resolution = np.float32(protocol['resolution_float32'])
    sizes = np.asarray(protocol['grid_sizes'], dtype=np.int64)
    poses = np.asarray(source['sensor_positions_float32'], dtype=np.float32)
    keys, static, dynamic, _ = aggregate_gt(gt_path, origin, resolution, sizes)
    centers = native.centers_from_indices(native.unpack(keys, sizes), origin, resolution)
    masks = {r: native.common_roi(centers, poses, r) for r in [10, 20, 30, 40, 50]}
    rows = []
    for previous in report['results']:
        if not previous['primary_scope'] or previous['role'] == 'baseline':
            continue
        path = Path(previous['map_pcd'])
        if native.sha256(path) != previous['map_sha256']:
            raise ValueError('Final map changed')
        radius = previous['removal_check_range_m']
        occupied = native.in_sorted_keys(keys, native.native_map_keys(path, origin, resolution, sizes))
        rows.append(dict({'method': previous['method'], 'role': previous['role'],
                          'scope': 'own_range_spatial_roi', 'roi_radius_m': radius,
                          'removal_check_range_m': radius, 'miss_count': previous['miss_count'],
                          'margin_m': previous['margin_m'], 'map_pcd': str(path),
                          'map_sha256': previous['map_sha256']},
                         **score_scope(occupied, static, dynamic, masks[radius])))
    result = {'status': 'complete',
              'protocol': 'GT voxel center within at least one sensor sphere of the method check radius; original GT point weights and native occupancy query retained',
              'comparison_note': 'Evaluation denominators vary across radii; use fixed-scope results for range comparisons',
              'actual_ray_test_mask': False,
              'source_evaluation': str(source_path), 'source_evaluation_sha256': native.sha256(source_path),
              'script': str(Path(__file__).resolve()), 'script_sha256': native.sha256(__file__),
              'results': rows}
    args.output.mkdir(parents=True)
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output / 'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    for row in rows:
        print(row['method'], row['evaluated_gt_points'],
              'SA {:.6f} DA {:.6f} AA {:.6f} HA {:.6f}'.format(
                  *[row[k] for k in ['SA_percent', 'DA_percent', 'AA_percent', 'HA_percent']]))


if __name__ == '__main__':
    main()
