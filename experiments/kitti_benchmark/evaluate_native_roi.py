#!/usr/bin/env python3
"""Point-weighted GT evaluation of native D-Map occupancy in a common spatial ROI.

The ROI is the union of radius-R spheres at the provided scan sensor positions,
tested at GT voxel centers, independently of every method's final output.
This is a final-map spatial evaluation, not a replay of valid free-space rays.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for data in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            digest.update(data)
    return digest.hexdigest()


def pcd_header(path):
    with Path(path).open('rb') as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('Missing PCD DATA header: {}'.format(path))
            parts = line.decode('ascii').split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                return header, stream.tell()


def read_cloud(path, fields):
    header, offset = pcd_header(path)
    expected = {'FIELDS': fields, 'SIZE': ['4'] * len(fields),
                'TYPE': ['F'] * len(fields), 'COUNT': ['1'] * len(fields),
                'DATA': ['binary']}
    for key, value in expected.items():
        if header.get(key) != value:
            raise ValueError('Unsupported {}: {}'.format(key, path))
    count = int(header['POINTS'][0])
    if Path(path).stat().st_size != offset + count * len(fields) * 4:
        raise ValueError('PCD payload size mismatch')
    return np.memmap(path, mode='r', dtype='<f4', offset=offset,
                     shape=(count, len(fields)))


def point_indices(xyz, origin, resolution):
    # Match float subtraction/division and floor(float) in AcquireCenter.
    return np.floor((np.asarray(xyz, dtype=np.float32) - origin) /
                    resolution).astype(np.int64)


def centers_from_indices(indices, origin, resolution):
    # C++ evaluates the last + resolution/2.0 in double, then stores float.
    base = indices.astype(np.float32) * resolution + origin
    return (base.astype(np.float64) + float(resolution) / 2.0).astype(np.float32)


def pack(indices, sizes):
    if not ((indices >= 0).all() and (indices < sizes).all()):
        raise ValueError('Point outside configured map bounds')
    return (indices[:, 0] * sizes[1] + indices[:, 1]) * sizes[2] + indices[:, 2]


def unpack(keys, sizes):
    return np.column_stack((keys // (sizes[1] * sizes[2]),
                            (keys // sizes[2]) % sizes[1], keys % sizes[2]))


def native_map_keys(path, origin, resolution, sizes):
    xyz = read_cloud(path, ['x', 'y', 'z'])
    if not np.isfinite(xyz).all():
        raise ValueError('Non-finite map centers')
    # Exported points are centers, so recover integer indices by rounding.
    indices = np.rint((xyz.astype(np.float64) - origin.astype(np.float64) -
                       float(resolution) / 2) / float(resolution)).astype(np.int64)
    if not np.array_equal(centers_from_indices(indices, origin, resolution), xyz):
        raise ValueError('Export does not exactly match native float32 centers')
    keys = np.sort(pack(indices, sizes))
    if len(np.unique(keys)) != len(keys):
        raise ValueError('Duplicate map voxels')
    return keys


def in_sorted_keys(query, keys):
    if not len(keys):
        return np.zeros(len(query), dtype=bool)
    positions = np.searchsorted(keys, query)
    return (positions < len(keys)) & (keys[np.minimum(positions, len(keys) - 1)] == query)


def common_roi(centers, poses, radius):
    selected = np.zeros(len(centers), dtype=bool)
    radius = np.float32(radius)
    for pose in poses:
        # Cheap x gate avoids allocating full XYZ deltas for every pose.
        candidates = np.flatnonzero(~selected & (np.abs(centers[:, 0] - pose[0]) <= radius))
        delta = centers[candidates] - pose
        d2 = delta[:, 0] ** 2 + delta[:, 1] ** 2 + delta[:, 2] ** 2
        selected[candidates[d2 <= radius * radius]] = True
    return selected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sweep', type=Path)
    parser.add_argument('--radius', type=float, default=10.0)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.radius) or args.radius <= 0:
        raise ValueError('ROI radius must be positive and finite')
    if args.output.exists():
        raise FileExistsError(args.output)
    experiment = json.loads((args.sweep / 'experiment_manifest.json').read_text())
    manifest_path = Path(experiment['input_manifest'])
    manifest = json.loads(manifest_path.read_text())
    params = yaml.safe_load(Path(experiment['baseline_params']).read_text())
    origin = np.asarray(params['environment'][:3], dtype=np.float32)
    resolution = np.float32(params['map_res_min'])
    sizes = np.ceil((np.asarray(params['environment'][3:], dtype=np.float32) - origin) /
                    resolution).astype(np.int64)
    dataset = Path(manifest['source_dataset'])
    gt_path = dataset / 'gt_cloud.pcd'
    poses = []
    for frame in manifest['frames']:
        path = dataset / 'pcd' / frame['file']
        if sha256(path) != frame['sha256']:
            raise ValueError('Source scan changed: {}'.format(path))
        header, _ = pcd_header(path)
        poses.append([float(x) for x in header['VIEWPOINT'][:3]])
    poses = np.asarray(poses, dtype=np.float32)
    if not np.isfinite(poses).all():
        raise ValueError('Non-finite sensor pose')
    final_stamp = manifest['frames'][-1]['stamp_ns']
    models = [('original', Path(experiment['baseline_final_map']), params)]
    for count in experiment['counts']:
        root = args.sweep / 'count_{}'.format(count)
        config = yaml.safe_load((root / 'effective_params.yaml').read_text())
        for key, value in params.items():
            if config[key] != value:
                raise ValueError('Baseline parameter mismatch: {}'.format(key))
        if (config['stale_miss_threshold'] != count or
                config['stale_depth_margin'] != experiment['stale_depth_margin_m'] or
                config['stale_check_range'] != args.radius or not config['stale_remove_en']):
            raise ValueError('Dynamic settings mismatch')
        models.append(('count_{}'.format(count), root / 'dynamic_final.pcd', config))
    maps = []
    for name, path, config in models:
        metadata = json.loads(path.with_suffix('.json').read_text())
        if metadata['stamp_ns'] != final_stamp or metadata['frame_id'] != params['fixed_frame']:
            raise ValueError('Final map timestamp/frame mismatch')
        keys = native_map_keys(path, origin, resolution, sizes)
        if len(keys) != metadata['point_count']:
            raise ValueError('Final voxel count mismatch')
        maps.append((name, path, keys, config))
    print('Validated source scans, common settings and four native map exports.', flush=True)

    gt = read_cloud(gt_path, ['x', 'y', 'z', 'intensity'])
    encoded = np.empty(len(gt), dtype=np.int64)
    totals = np.zeros(2, dtype=np.int64)
    for start in range(0, len(gt), 1000000):
        end = min(len(gt), start + 1000000)
        block = gt[start:end]
        if not np.isfinite(block).all() or not np.isin(block[:, 3], [0, 1]).all():
            raise ValueError('GT must have finite XYZ and binary 0/1 labels')
        labels = block[:, 3].astype(np.int64)
        totals += np.bincount(labels, minlength=2)
        encoded[start:end] = 2 * pack(point_indices(block[:, :3], origin, resolution), sizes) + labels
    # Aggregate for efficiency, but preserve EVERY original GT point's weight.
    label_keys, weights = np.unique(encoded, return_counts=True)
    del encoded
    gt_keys, inverse = np.unique(label_keys // 2, return_inverse=True)
    static = np.zeros(len(gt_keys), dtype=np.int64)
    dynamic = np.zeros(len(gt_keys), dtype=np.int64)
    is_static = label_keys % 2 == 0
    static[inverse[is_static]] = weights[is_static]
    dynamic[inverse[~is_static]] = weights[~is_static]
    assert [int(static.sum()), int(dynamic.sum())] == totals.tolist()
    centers = centers_from_indices(unpack(gt_keys, sizes), origin, resolution)
    roi = common_roi(centers, poses, args.radius)
    roi_keys, static, dynamic = gt_keys[roi], static[roi], dynamic[roi]
    n_static, n_dynamic = int(static.sum()), int(dynamic.sum())
    if not n_static or not n_dynamic:
        raise ValueError('ROI requires both GT classes to define all metrics')
    print('ROI: {} GT points ({} static, {} dynamic), {} voxels'.format(
        n_static + n_dynamic, n_static, n_dynamic, len(roi_keys)), flush=True)
    rows = []
    for name, path, keys, config in maps:
        occupied = in_sorted_keys(roi_keys, keys)
        static_kept = int(static[occupied].sum())
        dynamic_kept = int(dynamic[occupied].sum())
        sa = 100.0 * static_kept / n_static
        da = 100.0 * (n_dynamic - dynamic_kept) / n_dynamic
        rows.append({'method': name, 'margin_m': config.get('stale_depth_margin') if name != 'original' else None,
                     'count': config.get('stale_miss_threshold') if name != 'original' else None,
                     'SA_percent': sa, 'DA_percent': da, 'AA_percent': math.sqrt(sa * da),
                     'HA_percent': 2 * sa * da / (sa + da) if sa + da else 0.0,
                     'static_total': n_static, 'static_retained': static_kept,
                     'static_missing': n_static - static_kept, 'dynamic_total': n_dynamic,
                     'dynamic_remaining': dynamic_kept, 'dynamic_removed': n_dynamic - dynamic_kept,
                     'final_map_voxels': len(keys), 'occupied_gt_voxels_in_roi': int(occupied.sum()),
                     'map_pcd': str(path.resolve()), 'map_sha256': sha256(path)})
    report = {
        'status': 'complete', 'evaluation': 'Final native voxel occupancy queried by labeled GT points',
        'protocol': {
            'roi': 'Union of sensor-centered 3D spheres at all input scan poses; distance tested at native GT voxel center',
            'radius_m': args.radius, 'roi_independent_of_map_outputs': True,
            'roi_is_actual_ray_test_log': False,
            'query': 'Occupied iff GT point quantizes into a voxel in the final native center export; no nearest-neighbor tolerance',
            'weighting': 'Per original GT point, including repeated points and both labels within mixed voxels',
            'labels': {'0': 'static', '1': 'dynamic'},
            'empty_cells_without_gt': 'Excluded; no inferred free-space true negatives',
            'formulas_percent': {'SA': '100 * static_retained / static_total',
                                 'DA': '100 * dynamic_removed / dynamic_total',
                                 'AA': 'sqrt(SA * DA)', 'HA': '2 * SA * DA / (SA + DA), or 0 when both zero'},
            'quantization': 'Native float32 subtract/divide/floor/multiply/add; final half-resolution addition in double then float32',
            'grid_origin': origin.tolist(), 'resolution_m': float(params['map_res_min']),
            'grid_sizes': sizes.tolist(), 'roi_key_encoding': '(ix * ny + iy) * nz + iz',
            'scope_note': 'Custom spatial-ROI and native-occupancy protocol; not directly comparable with full-region nearest-neighbor benchmark scores',
        },
        'source': {'gt_pcd': str(gt_path), 'gt_sha256': sha256(gt_path),
                   'input_manifest': str(manifest_path), 'input_manifest_sha256': sha256(manifest_path),
                   'all_scan_hashes_verified': True, 'scan_count': len(poses),
                   'first_frame': manifest['first_frame'], 'last_frame': manifest['last_frame'],
                   'final_stamp_ns': final_stamp, 'frame_id': params['fixed_frame'],
                   'timestamp_policy': manifest['timestamp_policy'], 'sensor_positions_float32': poses.tolist(),
                   'script': str(Path(__file__).resolve()), 'script_sha256': sha256(__file__)},
        'coverage': {'full_gt_points': len(gt), 'full_static_points': int(totals[0]),
                     'full_dynamic_points': int(totals[1]), 'full_gt_voxels': len(gt_keys),
                     'roi_points': n_static + n_dynamic, 'roi_static_points': n_static,
                     'roi_dynamic_points': n_dynamic, 'roi_voxels': len(roi_keys),
                     'roi_mixed_label_voxels': int(np.count_nonzero((static > 0) & (dynamic > 0))),
                     'roi_percent_of_all_gt': 100.0 * (n_static + n_dynamic) / len(gt),
                     'roi_percent_of_static_gt': 100.0 * n_static / int(totals[0]),
                     'roi_percent_of_dynamic_gt': 100.0 * n_dynamic / int(totals[1])},
        'results': rows,
        'checks': ['source scan hashes match mapping manifest', 'identical spatial/input settings',
                   'matched final stamps and world frame', 'all exports exactly match native float32 center arithmetic',
                   'binary finite GT; aggregated weights preserve all original point counts',
                   'one output-independent ROI and identical class denominators for all four methods']}
    args.output.mkdir(parents=True)
    np.save(args.output / 'roi_voxel_keys.npy', roi_keys, allow_pickle=False)
    report['roi_keys_sha256'] = sha256(args.output / 'roi_voxel_keys.npy')
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output / 'metrics.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'coverage': report['coverage'], 'results': rows}, indent=2), flush=True)


if __name__ == '__main__':
    main()
