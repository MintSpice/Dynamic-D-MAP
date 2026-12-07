#!/usr/bin/env python3
"""Prepare exact native GT-occupancy categories from a completed evaluation."""
import argparse
import gc
import json
from pathlib import Path
import resource
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'kitti_benchmark'))
import evaluate_range_sweep as shared

native = shared.native
CATEGORIES = [
    ('static_retained', 'Static GT present', [70, 180, 110]),
    ('dynamic_remaining', 'Dynamic GT present', [255, 60, 60]),
    ('static_missing', 'Static GT absent', [255, 210, 50]),
    ('dynamic_absent', 'Dynamic GT absent', [70, 145, 255]),
    ('mixed', 'Both static and dynamic GT', [200, 100, 255]),
    ('unlabeled', 'Occupied without GT, unscored', [140, 140, 140]),
]


def save_centers(path, keys, origin, resolution, sizes):
    points = np.lib.format.open_memmap(str(path), mode='w+', dtype='<f4',
                                     shape=(len(keys), 3))
    for start in range(0, len(keys), 250000):
        block = keys[start:start + 250000]
        points[start:start + len(block)] = native.centers_from_indices(
            native.unpack(block, sizes), origin, resolution)
    points.flush()
    del points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation', required=True, type=Path)
    parser.add_argument('--method', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    report = json.loads(args.evaluation.read_text())
    selected = [r for r in report['results']
                if r['method'] == args.method and r['scope'] == 'full_provided_gt']
    assert report['status'] == 'complete' and len(selected) == 1
    row = selected[0]
    map_path, gt_path = Path(row['map_pcd']), Path(report['source']['gt_pcd'])
    assert native.sha256(map_path) == row['map_sha256']
    assert native.sha256(gt_path) == report['source']['gt_sha256']
    protocol = report['protocol']
    origin = np.asarray(protocol['grid_origin_float32'], dtype=np.float32)
    resolution = np.float32(protocol['resolution_float32'])
    sizes = np.asarray(protocol['grid_sizes'], dtype=np.int64)
    map_keys = native.native_map_keys(map_path, origin, resolution, sizes)
    print('Validated saved map: {:,} occupied voxels'.format(len(map_keys)), flush=True)
    keys, static, dynamic, totals = shared.aggregate_gt(gt_path, origin, resolution, sizes)
    gc.collect()
    occupied = native.in_sorted_keys(keys, map_keys)
    checked = {
        'static_total': int(totals[0]), 'dynamic_total': int(totals[1]),
        'static_retained': int(static[occupied].sum()),
        'static_missing': int(static[~occupied].sum()),
        'dynamic_remaining': int(dynamic[occupied].sum()),
        'dynamic_removed': int(dynamic[~occupied].sum()),
        'evaluated_gt_voxels': len(keys), 'occupied_gt_voxels': int(occupied.sum()),
    }
    assert all(row[k] == v for k, v in checked.items()), (row, checked)
    labels = np.full(len(keys), 255, dtype=np.uint8)
    static_only, dynamic_only = (static > 0) & (dynamic == 0), (dynamic > 0) & (static == 0)
    labels[static_only & occupied] = 0
    labels[dynamic_only & occupied] = 1
    labels[static_only & ~occupied] = 2
    labels[dynamic_only & ~occupied] = 3
    labels[(static > 0) & (dynamic > 0)] = 4
    assert not np.any(labels == 255)
    assert int(np.count_nonzero(labels == 4)) == report['coverage']['full_provided_gt']['mixed_label_voxels']
    unscored = map_keys[~native.in_sorted_keys(map_keys, keys)]
    assert len(map_keys) == checked['occupied_gt_voxels'] + len(unscored)
    args.output.mkdir(parents=True)
    categories = []
    for index, (name, description, color) in enumerate(CATEGORIES):
        mask = labels == index if index < 5 else None
        category_keys = keys[mask] if index < 5 else unscored
        path = args.output / (name + '.npy')
        save_centers(path, category_keys, origin, resolution, sizes)
        item = {'name': name, 'description': description, 'color_rgb': color,
                'topic': '/voxel_eval/' + name, 'file': str(path.resolve()),
                'voxel_count': len(category_keys), 'sha256': native.sha256(path)}
        if index < 5:
            hit = mask & occupied
            miss = mask & ~occupied
            item.update({'occupied_voxels': int(hit.sum()), 'absent_voxels': int(miss.sum()),
                         'static_present_points': int(static[hit].sum()),
                         'static_absent_points': int(static[miss].sum()),
                         'dynamic_present_points': int(dynamic[hit].sum()),
                         'dynamic_absent_points': int(dynamic[miss].sum())})
        categories.append(item)
        print('{}: {:,} voxels'.format(name, len(category_keys)), flush=True)
        del category_keys
    assert sum(c['voxel_count'] for c in categories[:5]) == len(keys)
    for field, metric in [('static_present_points', 'static_retained'),
                          ('static_absent_points', 'static_missing'),
                          ('dynamic_present_points', 'dynamic_remaining'),
                          ('dynamic_absent_points', 'dynamic_removed')]:
        assert sum(c[field] for c in categories[:5]) == row[metric]
    metadata = {
        'status': 'complete', 'dataset': 'AV2', 'method': args.method,
        'frame_id': 'world', 'resolution_m': float(resolution),
        'evaluation': str(args.evaluation.resolve()),
        'evaluation_sha256': native.sha256(args.evaluation),
        'source_map': str(map_path), 'source_map_sha256': row['map_sha256'],
        'source_gt': str(gt_path), 'source_gt_sha256': report['source']['gt_sha256'],
        'gt_points': int(totals.sum()), 'gt_voxels': len(keys),
        'all_gt_voxels_displayed': True, 'display_downsampling': False,
        'gt_roi_applied': False, 'absence_is_not_proof_of_deletion': True,
        'mixed_labels_displayed_separately': True,
        'all_pointwise_counts_match_saved_evaluation': True,
        'pointwise_counts': checked, 'categories': categories,
        'grid_origin_float32': origin.tolist(), 'grid_sizes': sizes.tolist(),
        'peak_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
    }
    (args.output / 'manifest.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print('Prepared full native voxel view. Peak RSS {:.1f} MiB.'.format(metadata['peak_rss_mib']), flush=True)


if __name__ == '__main__':
    main()
