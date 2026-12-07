#!/usr/bin/env python3
"""Score completed native D-Map maps against every supplied GT point.

Run with ROS Noetic sourced and /usr/bin/python3. Only the manifest's variants
are scored. This offline evaluator never starts a mapper and applies no range,
visibility, or method-specific mask to GT.
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path

import numpy as np
import yaml

import evaluate_range_sweep as shared


native = shared.native
require = shared.require
read_json = shared.read_json
resolve_from = shared.resolve_from


def validate_variants(experiment, root, prepared, manifest, origin, resolution, sizes):
    margin = experiment['stale_depth_margin_m']
    require(type(margin) in (int, float) and math.isfinite(margin) and margin > 0,
            'Declared stale depth margin must be a positive finite number')
    variants = experiment['variants']
    require(isinstance(variants, list) and len(variants) > 0,
            'Manifest must contain a nonempty variants list')
    specs = []
    for variant in variants:
        require(isinstance(variant['name'], str) and variant['name'].strip(),
                'Variant must have a nonempty name')
        require(type(variant['count']) is int and variant['count'] > 0,
                'Miss count must be a positive integer')
        radius = variant['range_m']
        require(type(radius) in (float, int) and math.isfinite(radius) and radius > 0,
                'Removal-check range must be positive and finite')
        directory = resolve_from(root, variant['directory'])
        specs.append(dict(variant, directory=directory, map=directory / 'dynamic_final.pcd'))
    require(len({s['name'] for s in specs}) == len(specs), 'Duplicate method names')
    require(len({str(s['map']) for s in specs}) == len(specs), 'Repeated final map path')
    require(len({(s['range_m'], s['count']) for s in specs}) == len(specs),
            'Repeated range/count setting')
    if 'counts' in experiment:
        require(all(type(c) is int and c > 0 for c in experiment['counts'])
                and set(experiment['counts']) == {s['count'] for s in specs},
                'Declared counts differ from variant settings')
    if 'stale_check_ranges_m' in experiment:
        require(set(experiment['stale_check_ranges_m']) == {s['range_m'] for s in specs},
                'Declared removal-check ranges differ from variant settings')

    expected_binaries = {str(resolve_from(root, path)): digest
                         for path, digest in experiment['dynamic_binaries_sha256'].items()}
    require(len(expected_binaries) == 2, 'Expected executable and library hashes')
    models, common_config, common_hashes = [], None, None
    expected_count = manifest['scan_count']
    require(type(expected_count) is int and expected_count > 0
            and expected_count == len(manifest['frames']),
            'Expected a nonempty input manifest with matching scan count')
    final_stamp = manifest['frames'][-1]['stamp_ns']
    for spec in specs:
        directory, path = spec['directory'], spec['map']
        config_path = directory / 'effective_params.yaml'
        config = yaml.safe_load(config_path.read_text())
        require(shared.spatial_config(config) == shared.spatial_config(prepared),
                'Shared setting differs from baseline: {}'.format(spec['name']))
        require(config['stale_remove_en'] is True
                and config['stale_check_range'] == spec['range_m']
                and type(config['stale_miss_threshold']) is int
                and config['stale_miss_threshold'] == spec['count']
                and type(config['stale_depth_margin']) in (int, float)
                and config['stale_depth_margin'] == margin
                and config['stale_reset_seconds'] == experiment['stale_reset_seconds'] == 5.0,
                'Dynamic setting mismatch: {}'.format(spec['name']))
        common = {key: value for key, value in config.items()
                  if key not in ('log_name', 'stale_check_range', 'stale_miss_threshold')}
        if common_config is None:
            common_config = common
        require(common == common_config, 'Variants differ beyond range/count/log path')
        run_manifest = read_json(directory.parent / 'experiment_manifest.json')
        require(run_manifest['input_bag_sha256'] == experiment['input_bag_sha256'],
                'Variant records a different canonical input')

        provenance = shared.binary_provenance(directory)
        actual_binaries = {record['path']: record['sha256']
                           for record in provenance['records'].values()}
        require(actual_binaries == expected_binaries,
                'Dynamic binaries differ from the experiment manifest')
        hashes = {name: record['sha256'] for name, record in provenance['records'].items()}
        if common_hashes is None:
            common_hashes = hashes
        require(hashes == common_hashes, 'Dynamic binaries differ between variants')

        exported = read_json(path.with_suffix('.json'))
        feed = read_json(path.with_suffix('.bag.json'))
        require(feed['processed_scans'] == expected_count,
                'Run did not acknowledge all {} scans: {}'.format(expected_count, spec['name']))
        require(feed['last_scan_stamp_ns'] == exported['stamp_ns'] == final_stamp,
                'Final stamp mismatch: {}'.format(spec['name']))
        require(feed['frame_id'] == exported['frame_id'] == prepared['fixed_frame'] == 'world'
                and feed['max_cloud_odom_gap_ms'] == 0.0,
                'Final frame or cloud/pose pairing mismatch')
        require(Path(exported['pcd']).resolve() == path.resolve()
                and Path(exported['input_bag']).resolve() == path.with_suffix('.bag').resolve()
                and exported['topic'] == '/dmap_gridmap' and exported['pcd_downsampled'] is False,
                'Unexpected final map export metadata')
        keys = native.native_map_keys(path, origin, resolution, sizes)
        require(len(keys) == exported['point_count'] == feed['final_voxel_messages'],
                'Final map point count mismatch')
        log_path = directory / 'dmap.log'
        records = re.findall(r'\[StaleVoxel\] .*?removed=(\d+),?\s+update=([0-9.]+)ms',
                             log_path.read_text())
        require(len(records) == expected_count,
                'Missing dynamic-stage record(s): {}'.format(spec['name']))
        models.append({
            'name': spec['name'], 'role': 'variant', 'path': path, 'keys': keys,
            'config': config, 'map_sha256': native.sha256(path),
            'binary_provenance': provenance,
            'effective_params_sha256': native.sha256(config_path),
            'export_metadata_sha256': native.sha256(path.with_suffix('.json')),
            'feed_metadata_sha256': native.sha256(path.with_suffix('.bag.json')),
            'dynamic_stage': {'scan_records': len(records),
                              'deletion_events': sum(int(record[0]) for record in records),
                              'log_sha256': native.sha256(log_path)},
        })
        print('Validated {}: {:,} native voxels'.format(spec['name'], len(keys)), flush=True)
    return models


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    require(not args.output.exists(), 'Refusing to overwrite an existing evaluation directory')
    root = args.experiment.resolve()
    experiment_path = root / 'experiment_manifest.json'
    experiment = read_json(experiment_path)
    baseline_params_path = resolve_from(root, experiment['baseline_params'])
    prepared = yaml.safe_load(baseline_params_path.read_text())
    require(prepared['map_res_min'] == experiment['map_resolution_m'] == 0.1
            and prepared['FOV_depth'] == experiment['occupied_insertion_range_m'] == 50.0
            and prepared['point_frame'] == prepared['fixed_frame'] == 'world'
            and prepared['sliding_en'] is False, 'Unexpected common map settings')
    environment = np.asarray(prepared['environment'], dtype=np.float32)
    require(environment.shape == (6,) and np.isfinite(environment).all(),
            'Expected six finite map bounds')
    origin = environment[:3]
    resolution = np.float32(prepared['map_res_min'])
    sizes = np.ceil((environment[3:] - origin) / resolution).astype(np.int64)
    require(np.all(sizes > 0) and math.prod(int(n) for n in sizes) <= np.iinfo(np.int64).max // 2,
            'Invalid or overflowing packed voxel grid')
    manifest, input_manifest_path, dataset, poses, bag_path, bag_hash = shared.validate_inputs(
        experiment, root)
    require(experiment['timestamp_policy'] == manifest['timestamp_policy'],
            'Experiment timestamp policy differs from the canonical input')
    print('Verified all source scans and canonical XYZ/poses/zero intensity.', flush=True)
    models = validate_variants(experiment, root, prepared, manifest, origin, resolution, sizes)

    gt_path = dataset / 'gt_cloud.pcd'
    gt_keys, static, dynamic, totals = shared.aggregate_gt(gt_path, origin, resolution, sizes)
    mask = np.ones(len(gt_keys), dtype=bool)
    coverage = {'full_provided_gt': {
        'gt_points': int(totals.sum()), 'static_points': int(totals[0]),
        'dynamic_points': int(totals[1]), 'gt_voxels': len(gt_keys),
        'mixed_label_voxels': int(np.count_nonzero((static > 0) & (dynamic > 0))),
        'percent_of_full_gt_points': 100.0,
        'percent_of_full_static': 100.0, 'percent_of_full_dynamic': 100.0,
    }}
    rows = []
    for model in models:
        occupied = native.in_sorted_keys(gt_keys, model['keys'])
        config = model['config']
        rows.append(dict({
            'method': model['name'], 'role': model['role'], 'scope': 'full_provided_gt',
            'primary_scope': True, 'removal_check_range_m': config['stale_check_range'],
            'miss_count': config['stale_miss_threshold'], 'margin_m': config['stale_depth_margin'],
            'insertion_range_m': config['FOV_depth'], 'final_map_voxels': len(model['keys']),
            'map_pcd': str(model['path']), 'map_sha256': model['map_sha256'],
        }, **shared.score_scope(occupied, static, dynamic, mask)))
    protocol = {
        'primary_scope': 'Every point in the provided gt_cloud.pcd, without a range/visibility mask',
        'supplemental_scope': None, 'method_specific_roi': False,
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
    }
    report = {
        'status': 'complete', 'protocol': protocol,
        'source': {
            'experiment_manifest': str(experiment_path),
            'experiment_manifest_sha256': native.sha256(experiment_path),
            'input_manifest': str(input_manifest_path),
            'input_manifest_sha256': native.sha256(input_manifest_path),
            'baseline_params': str(baseline_params_path),
            'baseline_params_sha256': native.sha256(baseline_params_path),
            'canonical_bag': str(bag_path), 'canonical_bag_sha256': bag_hash,
            'gt_pcd': str(gt_path), 'gt_sha256': native.sha256(gt_path),
            'scan_count': manifest['scan_count'], 'first_frame': manifest['first_frame'],
            'last_frame': manifest['last_frame'], 'final_stamp_ns': manifest['frames'][-1]['stamp_ns'],
            'frame_id': 'world', 'timestamp_policy': manifest['timestamp_policy'],
            'sensor_positions_float32': poses.tolist(),
            'all_scan_hashes_verified': True, 'canonical_xyz_and_poses_verified': True,
            'canonical_intensities_verified_zero': True,
            'script': str(Path(__file__).resolve()), 'script_sha256': native.sha256(__file__),
            'shared_helpers': str(Path(shared.__file__).resolve()),
            'shared_helpers_sha256': native.sha256(shared.__file__),
            'native_helpers': str(Path(native.__file__).resolve()),
            'native_helpers_sha256': native.sha256(native.__file__),
        },
        'exact_method_settings_and_provenance': [
            {key: value for key, value in model.items() if key not in ('path', 'keys')}
            for model in models],
        'coverage': coverage, 'results': rows,
        'checks': [
            'all {} source scan hashes and canonical bag hash match recorded input'.format(manifest['scan_count']),
            'canonical XYZ/VIEWPOINT poses match source and all mapper intensity values are zero',
            'every run acknowledged all {} paired scans and the input manifest final world-frame stamp ({} ns)'.format(
                manifest['scan_count'], manifest['frames'][-1]['stamp_ns']),
            'common settings match baseline; variants differ only in range/count/log path',
            'all variants use the manifest executable/library hashes and recorded linked library',
            'native exports exactly match float32 grid centers and contain unique voxels',
            'GT aggregation preserves every original point and both labels in mixed voxels',
            'every variant uses all provided GT points with identical class denominators',
        ],
    }
    # Create the destination only after successful validation/scoring; never replace a result.
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'metrics.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with (args.output / 'metrics.json').open('x') as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'coverage': coverage, 'results': rows}, indent=2), flush=True)


if __name__ == '__main__':
    main()
