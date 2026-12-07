#!/usr/bin/env python3
"""Score native D-Map range sweeps on all GT and one shared 50 m spatial ROI.

Run with ROS Noetic sourced and /usr/bin/python3. This reads completed results;
it never starts a mapper. The primary scope is every provided GT point. The
supplemental scope tests each GT voxel center against the union of 50 m spheres
at all input sensor positions, irrespective of a method's removal-check range.
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path

import numpy as np
import yaml

import evaluate_native_roi as native


COMMON_RADIUS_M = 50.0
# The original eight-case KITTI00 model validator retains its fixed protocol.
# Shared input validation instead uses the recorded sequence's scan count.
SCAN_COUNT = 141
STALE_FIELDS = {
    'stale_remove_en', 'stale_check_range', 'stale_depth_margin',
    'stale_miss_threshold', 'stale_reset_seconds',
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path):
    return json.loads(Path(path).read_text())


def resolve_from(root, value):
    path = Path(value)
    return (path if path.is_absolute() else root / path).resolve()


def spatial_config(config):
    # Baseline leaves this at the code default; dynamic runs record it explicitly.
    result = {k: v for k, v in config.items()
              if k not in STALE_FIELDS and k != 'log_name'}
    result.setdefault('sliding_thres', 10.0)
    return result


def validate_inputs(experiment, sweep):
    input_manifest_path = resolve_from(sweep, experiment['input_manifest'])
    manifest = read_json(input_manifest_path)
    frames = manifest['frames']
    expected_count = manifest['scan_count']
    require(type(expected_count) is int and expected_count > 0
            and type(experiment['scan_count']) is int
            and experiment['scan_count'] == expected_count == len(frames),
            'Source scan count differs from the nonempty input manifest')
    require(len({f['file'] for f in frames}) == expected_count, 'Duplicate source frames')
    stamps = [int(f['stamp_ns']) for f in frames]
    require(all(a < b for a, b in zip(stamps, stamps[1:])), 'Non-increasing source stamps')
    require(experiment.get('gt_used_for_mapping') is False,
            'Experiment must declare that GT was not supplied to the mapper')
    dataset = Path(manifest['source_dataset']).resolve()
    source_paths, poses = [], []
    for frame in frames:
        path = dataset / 'pcd' / frame['file']
        require(native.sha256(path) == frame['sha256'], 'Source scan changed: {}'.format(path))
        header, _ = native.pcd_header(path)
        pose = np.asarray(header['VIEWPOINT'], dtype=np.float64)
        require(pose.shape == (7,) and np.isfinite(pose).all(), 'Invalid source pose')
        norm = np.linalg.norm(pose[3:])
        require(abs(norm - 1.0) <= 1e-3, 'Invalid source quaternion')
        pose[3:] /= norm
        source_paths.append(path)
        poses.append(pose)
    poses = np.asarray(poses, dtype=np.float64)
    bag_path = resolve_from(sweep, experiment['input_bag'])
    bag_hash = native.sha256(bag_path)
    require(bag_hash == experiment['input_bag_sha256'], 'Canonical input bag changed')

    # Verify the actual mapper input, rather than relying on a GT-usage statement.
    try:
        import rosbag
    except ImportError as error:
        raise RuntimeError('Source ROS Noetic and use /usr/bin/python3 to validate canonical.bag') from error
    cloud_count, odom_count, point_count = 0, 0, 0
    with rosbag.Bag(str(bag_path), 'r') as bag:
        for topic, msg, bag_stamp in bag.read_messages():
            require(topic in ('/Odometry', '/cloud_registered'),
                    'Unexpected canonical input topic: {}'.format(topic))
            index = odom_count if topic == '/Odometry' else cloud_count
            require(index < expected_count, 'Too many input messages')
            require(msg.header.stamp.to_nsec() == bag_stamp.to_nsec() == stamps[index],
                    'Canonical input stamp/order mismatch')
            require(msg.header.frame_id == 'world', 'Canonical input is not world-frame')
            if topic == '/Odometry':
                position, orientation = msg.pose.pose.position, msg.pose.pose.orientation
                actual = np.asarray([position.x, position.y, position.z,
                                     orientation.w, orientation.x, orientation.y, orientation.z])
                require(np.array_equal(actual, poses[index]), 'Canonical VIEWPOINT pose mismatch')
                odom_count += 1
            else:
                fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
                require(fields == [(name, 4 * i, 7, 1)
                                   for i, name in enumerate(('x', 'y', 'z', 'intensity'))],
                        'Unexpected canonical point fields')
                require(not msg.is_bigendian and msg.height == 1 and msg.point_step == 16
                        and msg.row_step == 16 * msg.width and len(msg.data) == msg.row_step,
                        'Unexpected canonical point layout')
                points = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 4)
                require(len(points) == frames[index]['points'], 'Canonical point count mismatch')
                require(np.isfinite(points).all() and np.all(points[:, 3] == 0),
                        'Mapper input must have finite XYZ and zero intensity, with no GT labels')
                source = native.read_cloud(source_paths[index], ['x', 'y', 'z', 'intensity'])
                require(np.array_equal(points[:, :3], source[:, :3]),
                        'Canonical XYZ differs from the recorded world-frame source')
                point_count += len(points)
                cloud_count += 1
    require(cloud_count == odom_count == expected_count, 'Incomplete canonical cloud/pose pairs')
    require(point_count == manifest['input_point_count'], 'Canonical total point count mismatch')
    return manifest, input_manifest_path, dataset, poses[:, :3].astype(np.float32), bag_path, bag_hash


def binary_provenance(root, baseline=False):
    prefix = 'final_' if baseline else ''
    hash_file = root / (prefix + 'binary_sha256.txt')
    records = {}
    for line in hash_file.read_text().splitlines():
        digest, filename = line.split(None, 1)
        require(re.fullmatch(r'[0-9a-f]{64}', digest) is not None, 'Invalid binary SHA256')
        path = Path(filename.lstrip('*')).resolve()
        require(path.name not in records, 'Duplicate binary provenance entry')
        require(native.sha256(path) == digest, 'Recorded binary no longer matches: {}'.format(path))
        records[path.name] = {'path': str(path), 'sha256': digest}
    require(set(records) == {'example', 'libdmap_lib.so'}, 'Incomplete binary provenance')
    linked_file = root / (prefix + 'linked_libraries.txt')
    require('libdmap_lib.so => ' + records['libdmap_lib.so']['path'] in linked_file.read_text(),
            'Recorded dynamic-link resolution differs from the hashed D-Map library')
    return {'records': records, 'hash_file_sha256': native.sha256(hash_file),
            'linked_libraries_sha256': native.sha256(linked_file)}


def validate_models(experiment, sweep, prepared, manifest, origin, resolution, sizes):
    expected_new = {(float(r), c) for r in (20, 30, 40, 50) for c in (1, 2)}
    variants = experiment['variants']
    references = experiment['reference_variants']
    require(len(variants) == 8 and {(float(v['range_m']), v['count']) for v in variants} == expected_new,
            'Manifest must contain all eight range 20/30/40/50 m by count 1/2 variants')
    require(len(references) == 2 and {(float(v['range_m']), v['count']) for v in references}
            == {(10.0, 1), (10.0, 2)}, 'Expected both original 10 m count references')
    baseline_map = resolve_from(sweep, experiment['baseline_final_map'])
    specs = [{'name': 'original', 'role': 'baseline', 'map': baseline_map,
              'directory': baseline_map.parent}]
    for role, descriptors in [('reference', references), ('sweep', variants)]:
        for descriptor in descriptors:
            require(type(descriptor['count']) is int, 'Count must be an integer')
            root = resolve_from(sweep, descriptor['directory'])
            specs.append(dict(descriptor, role=role, directory=root, map=root / 'dynamic_final.pcd'))
    require(len({s['name'] for s in specs}) == len(specs), 'Duplicate method names')
    require(len({str(s['map']) for s in specs}) == len(specs), 'Repeated final map path')
    models, common_dynamic_hashes, common_dynamic_config = [], None, None
    last_stamp = manifest['frames'][-1]['stamp_ns']
    for spec in specs:
        root, path = spec['directory'], spec['map']
        baseline = spec['role'] == 'baseline'
        config_path = root / ('final_effective_params.yaml' if baseline else 'effective_params.yaml')
        config = yaml.safe_load(config_path.read_text())
        require(spatial_config(config) == spatial_config(prepared),
                'Shared setting changed: {}'.format(spec['name']))
        if baseline:
            require(not config.get('stale_remove_en', False), 'Baseline has stale removal enabled')
        else:
            require(config['stale_remove_en'] is True
                    and config['stale_check_range'] == spec['range_m']
                    and type(config['stale_miss_threshold']) is int
                    and config['stale_miss_threshold'] == spec['count']
                    and config['stale_depth_margin'] == experiment['stale_depth_margin_m'] == 0.10
                    and config['stale_reset_seconds'] == experiment['stale_reset_seconds'] == 5.0,
                    'Dynamic setting mismatch: {}'.format(spec['name']))
            common = {k: v for k, v in config.items()
                      if k not in ('log_name', 'stale_check_range', 'stale_miss_threshold')}
            if common_dynamic_config is None:
                common_dynamic_config = common
            require(common == common_dynamic_config, 'Dynamic variants differ beyond range/count/log path')
            parent_manifest = read_json(root.parent / 'experiment_manifest.json')
            require(parent_manifest['input_bag_sha256'] == experiment['input_bag_sha256'],
                    'Reference/variant records a different canonical input')
        provenance = binary_provenance(root, baseline)
        if not baseline:
            if 'dynamic_binaries_sha256' in experiment:
                recorded = {v['path']: v['sha256'] for v in provenance['records'].values()}
                expected = {str(resolve_from(sweep, p)): h
                            for p, h in experiment['dynamic_binaries_sha256'].items()}
                require(recorded == expected, 'Dynamic binaries differ from the sweep manifest')
            hashes = {k: v['sha256'] for k, v in provenance['records'].items()}
            if common_dynamic_hashes is None:
                common_dynamic_hashes = hashes
            require(hashes == common_dynamic_hashes, 'Dynamic binary/library differs between variants')
        exported = read_json(path.with_suffix('.json'))
        feed = read_json(path.with_suffix('.bag.json'))
        require(feed['processed_scans'] == manifest['scan_count'] == SCAN_COUNT,
                'Run did not acknowledge all 141 scans: {}'.format(spec['name']))
        require(feed['last_scan_stamp_ns'] == exported['stamp_ns'] == last_stamp,
                'Final stamp mismatch: {}'.format(spec['name']))
        require(feed['frame_id'] == exported['frame_id'] == prepared['fixed_frame'] == 'world'
                and feed['max_cloud_odom_gap_ms'] == 0.0, 'Final frame or input pairing mismatch')
        require(Path(exported['pcd']).resolve() == path.resolve()
                and Path(exported['input_bag']).resolve() == path.with_suffix('.bag').resolve()
                and exported['topic'] == '/dmap_gridmap' and exported['pcd_downsampled'] is False,
                'Unexpected final map export metadata')
        keys = native.native_map_keys(path, origin, resolution, sizes)
        require(len(keys) == exported['point_count'] == feed['final_voxel_messages'],
                'Final map point count mismatch')
        stage = None
        if not baseline:
            log = (root / 'dmap.log').read_text()
            records = re.findall(r'\[StaleVoxel\] .*?removed=(\d+),?\s+update=([0-9.]+)ms', log)
            require(len(records) == SCAN_COUNT, 'Missing dynamic-stage record(s): {}'.format(spec['name']))
            stage = {'scan_records': len(records),
                     'deletion_events': sum(int(record[0]) for record in records),
                     'log_sha256': native.sha256(root / 'dmap.log')}
        models.append({'name': spec['name'], 'role': spec['role'], 'path': path,
                       'keys': keys, 'config': config,
                       'map_sha256': native.sha256(path), 'binary_provenance': provenance,
                       'effective_params_sha256': native.sha256(config_path),
                       'export_metadata_sha256': native.sha256(path.with_suffix('.json')),
                       'feed_metadata_sha256': native.sha256(path.with_suffix('.bag.json')),
                       'dynamic_stage': stage})
        print('Validated {}: {:,} native voxels'.format(spec['name'], len(keys)), flush=True)
    return models


def aggregate_gt(gt_path, origin, resolution, sizes):
    gt = native.read_cloud(gt_path, ['x', 'y', 'z', 'intensity'])
    require(len(gt) > 0, 'GT is empty')
    encoded = np.empty(len(gt), dtype=np.int64)
    totals = np.zeros(2, dtype=np.int64)
    for start in range(0, len(gt), 1000000):
        end = min(len(gt), start + 1000000)
        block = gt[start:end]
        require(np.isfinite(block).all() and np.isin(block[:, 3], [0, 1]).all(),
                'GT must contain finite XYZ and binary labels 0/1')
        labels = block[:, 3].astype(np.int64)
        totals += np.bincount(labels, minlength=2)
        encoded[start:end] = 2 * native.pack(native.point_indices(block[:, :3], origin, resolution), sizes) + labels
    label_keys, weights = np.unique(encoded, return_counts=True)
    del encoded
    keys, inverse = np.unique(label_keys // 2, return_inverse=True)
    static = np.zeros(len(keys), dtype=np.int64)
    dynamic = np.zeros(len(keys), dtype=np.int64)
    is_static = label_keys % 2 == 0
    static[inverse[is_static]] = weights[is_static]
    dynamic[inverse[~is_static]] = weights[~is_static]
    require([int(static.sum()), int(dynamic.sum())] == totals.tolist(), 'GT weights were lost')
    require(np.all(totals > 0), 'Both GT classes are required')
    return keys, static, dynamic, totals


def score_scope(occupied, static, dynamic, mask):
    n_static, n_dynamic = int(static[mask].sum()), int(dynamic[mask].sum())
    require(n_static > 0 and n_dynamic > 0, 'Both classes are required in every evaluation scope')
    kept = occupied & mask
    tn, fn = int(static[kept].sum()), int(dynamic[kept].sum())
    fp, tp = n_static - tn, n_dynamic - fn
    sa, da = 100.0 * tn / n_static, 100.0 * tp / n_dynamic
    return {'SA_percent': sa, 'DA_percent': da, 'AA_percent': math.sqrt(sa * da),
            'HA_percent': 2 * sa * da / (sa + da) if sa + da else 0.0,
            'static_total': n_static, 'static_retained': tn, 'static_missing': fp,
            'dynamic_total': n_dynamic, 'dynamic_remaining': fn, 'dynamic_removed': tp,
            'TP_dynamic_absent': tp, 'FP_static_absent': fp,
            'TN_static_occupied': tn, 'FN_dynamic_occupied': fn,
            'evaluated_gt_points': n_static + n_dynamic,
            'evaluated_gt_voxels': int(mask.sum()),
            'occupied_gt_voxels': int(np.count_nonzero(kept))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sweep', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    require(not args.output.exists(), 'Refusing to overwrite an existing evaluation directory')
    sweep = args.sweep.resolve()
    experiment_path = sweep / 'experiment_manifest.json'
    experiment = read_json(experiment_path)
    baseline_params_path = resolve_from(sweep, experiment['baseline_params'])
    prepared = yaml.safe_load(baseline_params_path.read_text())
    require(prepared['map_res_min'] == experiment['map_resolution_m'] == 0.1
            and prepared['FOV_depth'] == experiment['occupied_insertion_range_m'] == 50.0
            and prepared['point_frame'] == prepared['fixed_frame'] == 'world'
            and prepared['sliding_en'] is False, 'Unexpected common map settings')
    origin = np.asarray(prepared['environment'][:3], dtype=np.float32)
    resolution = np.float32(prepared['map_res_min'])
    sizes = np.ceil((np.asarray(prepared['environment'][3:], dtype=np.float32) - origin) /
                    resolution).astype(np.int64)
    require(np.all(sizes > 0) and math.prod(int(n) for n in sizes) <= np.iinfo(np.int64).max // 2,
            'Invalid or overflowing packed voxel grid')
    manifest, input_manifest_path, dataset, poses, bag_path, bag_hash = validate_inputs(experiment, sweep)
    print('Verified all source scans and canonical XYZ/poses/zero intensity.', flush=True)
    models = validate_models(experiment, sweep, prepared, manifest, origin, resolution, sizes)
    gt_path = dataset / 'gt_cloud.pcd'
    gt_keys, static, dynamic, totals = aggregate_gt(gt_path, origin, resolution, sizes)
    centers = native.centers_from_indices(native.unpack(gt_keys, sizes), origin, resolution)
    roi = native.common_roi(centers, poses, COMMON_RADIUS_M)
    del centers
    scopes = [('full_provided_gt', np.ones(len(gt_keys), dtype=bool)), ('common_roi_50m', roi)]
    rows, coverage = [], {}
    for scope, mask in scopes:
        ns, nd = int(static[mask].sum()), int(dynamic[mask].sum())
        require(ns > 0 and nd > 0, 'Empty GT class in scope {}'.format(scope))
        coverage[scope] = {'gt_points': ns + nd, 'static_points': ns, 'dynamic_points': nd,
                           'gt_voxels': int(mask.sum()),
                           'mixed_label_voxels': int(np.count_nonzero(mask & (static > 0) & (dynamic > 0))),
                           'percent_of_full_gt_points': 100.0 * (ns + nd) / int(totals.sum()),
                           'percent_of_full_static': 100.0 * ns / int(totals[0]),
                           'percent_of_full_dynamic': 100.0 * nd / int(totals[1])}
    for model in models:
        occupied = native.in_sorted_keys(gt_keys, model['keys'])
        config = model['config']
        for scope, mask in scopes:
            rows.append(dict({'method': model['name'], 'role': model['role'], 'scope': scope,
                              'primary_scope': scope == 'full_provided_gt',
                              'removal_check_range_m': config.get('stale_check_range'),
                              'miss_count': config.get('stale_miss_threshold'),
                              'margin_m': config.get('stale_depth_margin'),
                              'insertion_range_m': config['FOV_depth'],
                              'final_map_voxels': len(model['keys']),
                              'map_pcd': str(model['path']), 'map_sha256': model['map_sha256']},
                             **score_scope(occupied, static, dynamic, mask)))
    model_provenance = [{k: v for k, v in model.items() if k not in ('path', 'keys')}
                        for model in models]
    report = {
        'status': 'complete',
        'protocol': {
            'primary_scope': 'Every point in the provided gt_cloud.pcd, without a range/visibility mask',
            'supplemental_scope': 'One common union of 50 m sensor-centered spheres, tested at native GT voxel centers',
            'common_roi_radius_m': COMMON_RADIUS_M,
            'method_specific_roi': False, 'roi_is_actual_ray_test_log': False,
            'query': 'GT XYZ quantized to final native occupied voxels; no nearest-neighbor distance tolerance',
            'weighting': 'Each original GT point counts, including repeats and both labels in mixed voxels',
            'labels': {'0': 'static', '1': 'dynamic'},
            'confusion_positive_class': 'Dynamic: absent final occupied voxel is the predicted positive',
            'absence_caveat': 'Absence combines deleted and never-inserted points; it is not a deletion-event log',
            'unlabeled_empty_space': 'Excluded; no inferred free-space true negatives',
            'formulas_percent': {'SA': '100*TN/(TN+FP)', 'DA': '100*TP/(TP+FN)',
                                 'AA': 'sqrt(SA*DA)', 'HA': '2*SA*DA/(SA+DA), or 0 when both zero'},
            'quantization': 'Audited float32 native grid operations, final half-resolution addition in double then float32',
            'grid_origin_float32': origin.tolist(), 'resolution_float32': float(resolution),
            'grid_sizes': sizes.tolist(),
            'comparison_caveat': 'Native-occupancy protocol and these dataset/config versions must be reported; scores are not automatically interchangeable with published benchmark or generic nearest-neighbor scores',
        },
        'source': {'experiment_manifest': str(experiment_path),
                   'experiment_manifest_sha256': native.sha256(experiment_path),
                   'input_manifest': str(input_manifest_path), 'input_manifest_sha256': native.sha256(input_manifest_path),
                   'baseline_params': str(baseline_params_path), 'baseline_params_sha256': native.sha256(baseline_params_path),
                   'canonical_bag': str(bag_path), 'canonical_bag_sha256': bag_hash,
                   'gt_pcd': str(gt_path), 'gt_sha256': native.sha256(gt_path),
                   'scan_count': SCAN_COUNT, 'first_frame': manifest['first_frame'], 'last_frame': manifest['last_frame'],
                   'final_stamp_ns': manifest['frames'][-1]['stamp_ns'], 'frame_id': 'world',
                   'timestamp_policy': manifest['timestamp_policy'], 'sensor_positions_float32': poses.tolist(),
                   'all_scan_hashes_verified': True, 'canonical_xyz_and_poses_verified': True,
                   'canonical_intensities_verified_zero': True,
                   'script': str(Path(__file__).resolve()), 'script_sha256': native.sha256(__file__),
                   'native_helpers': str(Path(native.__file__).resolve()),
                   'native_helpers_sha256': native.sha256(native.__file__)},
        'exact_method_settings_and_provenance': model_provenance,
        'coverage': coverage, 'results': rows,
        'checks': ['all 141 source scan hashes and canonical bag hash match recorded input',
                   'canonical XYZ/VIEWPOINT poses match source and all mapper intensity values are zero',
                   'every run acknowledged all 141 paired scans and the same final world-frame stamp',
                   'common map settings match baseline; dynamic settings differ only in count/range/log path',
                   'all dynamic runs use identical recorded executable/library hashes and linked library',
                   'native exports exactly match float32 grid centers and contain unique voxels',
                   'GT aggregation preserves every original point and both labels in mixed voxels',
                   'full GT and a single output-independent 50 m ROI have identical denominators across methods'],
    }
    args.output.mkdir(parents=True)
    roi_path = args.output / 'common_roi50m_voxel_keys.npy'
    np.save(roi_path, gt_keys[roi], allow_pickle=False)
    report['common_roi_keys_sha256'] = native.sha256(roi_path)
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output / 'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'coverage': coverage, 'results': rows}, indent=2), flush=True)


if __name__ == '__main__':
    main()
