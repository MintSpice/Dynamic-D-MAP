#!/usr/bin/env python3
"""Evaluate weighted D-Map outputs against every original GT point.

Source ROS Noetic and use /usr/bin/python3. Run under stop_on_oom.py only after
mapping finishes. GT aggregation preserves original point weights; ray-length
weights belong to the mapping algorithm and do not change metric weighting.
Only one final map's keys are retained at a time. Historical helpers are read
without modifying their count-based runners or evaluators.
"""
import argparse
import csv
import gc
import json
import math
from pathlib import Path
import re
import resource
import sys

import numpy as np
import yaml

LEGACY = Path(__file__).resolve().parents[1] / 'kitti_benchmark'
sys.path.insert(0, str(LEGACY))
import evaluate_range_sweep as shared
import validate_saved_exports as snapshots

native = shared.native
require = shared.require
read_json = shared.read_json
resolve_from = shared.resolve_from
ALGORITHM = 'ray_length_weighted_free_evidence'
CHUNK_POINTS = 250_000


def oom_count():
    for line in Path('/proc/vmstat').read_text().splitlines():
        key, value = line.split()
        if key == 'oom_kill':
            return int(value)
    raise RuntimeError('Kernel OOM counter unavailable')


def no_oom(initial):
    require(oom_count() == initial, 'New OOM detected; stop without retry')


def positive_number(value, name):
    require(type(value) in (int, float) and math.isfinite(value) and value > 0,
            name + ' must be a positive finite number')
    return value


def spatial_config(config):
    # Legacy spatial_config knows the old count key. Filter the new score key
    # here only; historical helpers and their validation semantics stay intact.
    return shared.spatial_config({k: v for k, v in config.items()
                                  if k != 'stale_score_threshold'})


def validate_manifest(experiment, root):
    require(experiment['algorithm'] == ALGORITHM, 'Expected weighted free-evidence algorithm')
    require('counts' not in experiment and 'count' not in experiment,
            'Weighted experiments must not declare integer miss counts')
    margin = positive_number(experiment['stale_depth_margin_m'], 'Depth margin')
    require(margin == 0.20 and experiment['stale_check_ranges_m'] == [20.0],
            'This experiment requires 20 m range and 0.20 m margin')
    thresholds = experiment['score_thresholds']
    require(isinstance(thresholds, list) and len(thresholds) == 4
            and all(type(x) in (int, float) and math.isfinite(x) and x > 0 for x in thresholds)
            and set(thresholds) == {1.0, 1.5, 2.0, 2.5},
            'Expected the four requested weighted score thresholds')
    variants = experiment['variants']
    require(isinstance(variants, list) and len(variants) == len(thresholds),
            'Weighted variant count differs from declared thresholds')
    specs = []
    for variant in variants:
        require('count' not in variant and 'miss_count' not in variant,
                'A weighted variant cannot contain an integer miss count')
        require(isinstance(variant['name'], str) and variant['name'].strip(), 'Empty method name')
        threshold = positive_number(variant['score_threshold'], 'Score threshold')
        require(type(variant['range_m']) in (int, float) and variant['range_m'] == 20.0,
                'Unexpected removal-check range')
        directory = resolve_from(root, variant['directory'])
        require(directory.parent == root, 'Variant must be directly within the experiment root')
        specs.append(dict(variant, directory=directory, path=directory / 'dynamic_final.pcd'))
    require(len({s['name'] for s in specs}) == len(specs)
            and len({s['directory'] for s in specs}) == len(specs)
            and {s['score_threshold'] for s in specs} == set(thresholds),
            'Duplicate or missing weighted variant')
    executable = resolve_from(root, experiment['mapping_executable'])
    library = resolve_from(root, experiment['mapping_library'])
    binaries = {str(resolve_from(root, path)): value
                for path, value in experiment['dynamic_binaries_sha256'].items()}
    require(set(binaries) == {str(executable), str(library)} and executable != library,
            'Expected the explicit weighted executable and library hashes')
    require(executable.name == 'example' and library.name == 'libdmap_lib.so',
            'Unexpected mapper/library basename for recorded provenance')
    return specs, binaries


def validate_metadata(spec, experiment, root, prepared, manifest, expected_binaries):
    directory, path = spec['directory'], spec['path']
    params_path = directory / 'effective_params.yaml'
    config = yaml.safe_load(params_path.read_text())
    require('stale_miss_threshold' not in config,
            'Weighted run must use the score parameter without legacy fallback')
    require(spatial_config(config) == spatial_config(prepared),
            'Shared settings differ from the prepared input: ' + spec['name'])
    require(config['stale_remove_en'] is True
            and type(config['stale_score_threshold']) in (int, float)
            and config['stale_score_threshold'] == spec['score_threshold']
            and type(config['stale_check_range']) in (int, float)
            and config['stale_check_range'] == spec['range_m']
            and config['stale_depth_margin'] == experiment['stale_depth_margin_m']
            and config['stale_reset_seconds'] == experiment['stale_reset_seconds'] == 5.0,
            'Weighted settings mismatch: ' + spec['name'])
    provenance = shared.binary_provenance(directory)
    actual = {record['path']: record['sha256'] for record in provenance['records'].values()}
    require(actual == expected_binaries, 'Recorded executable/library differs from weighted manifest')
    exported = read_json(path.with_suffix('.json'))
    feed = read_json(path.with_suffix('.bag.json'))
    expected_count, final_stamp = manifest['scan_count'], manifest['frames'][-1]['stamp_ns']
    require(feed['processed_scans'] == expected_count
            and feed['last_scan_stamp_ns'] == exported['stamp_ns'] == final_stamp,
            'Incomplete scan acknowledgments or final timestamp mismatch')
    require(feed['frame_id'] == exported['frame_id'] == prepared['fixed_frame'] == 'world'
            and feed['max_cloud_odom_gap_ms'] == 0.0,
            'Final frame or cloud/pose pairing mismatch')
    require(Path(exported['pcd']).resolve() == path
            and Path(exported['input_bag']).resolve() == path.with_suffix('.bag')
            and exported['topic'] == '/dmap_gridmap' and exported['pcd_downsampled'] is False,
            'Unexpected native export metadata')
    require(exported['point_count'] == feed['final_voxel_messages'], 'Final point count mismatch')
    log_path = directory / 'dmap.log'
    log = log_path.read_text()
    headers = re.findall(r'\[StaleVoxel\] evidence=ray_length_weight score_threshold=(\S+)', log)
    require(len(headers) == 1 and float(headers[0]) == float(format(spec['score_threshold'], '.6g')),
            'Run log does not identify the requested weighted score mode')
    require('legacy name' not in log and 'Invalid parameters; removal disabled' not in log,
            'Run used legacy parameters or disabled weighted removal')
    stages = re.findall(r'\[StaleVoxel\] .*?removed=(\d+),?\s+update=([0-9.]+)ms', log)
    require(len(stages) == expected_count, 'Missing weighted-stage record(s)')
    return {
        'name': spec['name'], 'role': 'variant', 'path': path,
        'config': config, 'point_count': exported['point_count'],
        'binary_provenance': provenance,
        'effective_params_sha256': native.sha256(params_path),
        'export_metadata_sha256': native.sha256(path.with_suffix('.json')),
        'feed_metadata_sha256': native.sha256(path.with_suffix('.bag.json')),
        'dynamic_stage': {'scan_records': len(stages),
                          'deletion_events': sum(int(s[0]) for s in stages),
                          'log_sha256': native.sha256(log_path),
                          'misses_meaning': 'Count of positive-weight evidence events, not accumulated score'},
    }


def snapshot_keys(path, expected_count, final_stamp, origin, resolution, sizes, initial_oom):
    """Compare native PCD with its snapshot and validate centers in small chunks."""
    buffer, cloud, info = snapshots.read_bag_cloud(path.with_suffix('.bag'))
    pcd = None
    try:
        pcd = snapshots.read_pcd(path)
        require(len(pcd) == cloud.size == expected_count, 'Snapshot/PCD/metadata count mismatch')
        require(info['frame_id'] == 'world'
                and info['stamp_ns'] == info['bag_stamp_ns'] == final_stamp,
                'Actual snapshot stamp/frame mismatch')
        keys = np.empty(len(pcd), dtype=np.int64)
        for start in range(0, len(pcd), CHUNK_POINTS):
            no_oom(initial_oom)
            end = min(start + CHUNK_POINTS, len(pcd))
            xyz = pcd[start:end]
            require(np.isfinite(xyz).all(), 'Nonfinite native map XYZ')
            for axis, name in enumerate(('x', 'y', 'z')):
                require(np.array_equal(xyz[:, axis], cloud[0, start:end][name]),
                        'Snapshot and native PCD XYZ/order differ')
            indices = np.rint((xyz.astype(np.float64) - origin.astype(np.float64)
                               - float(resolution) / 2.0) / float(resolution)).astype(np.int64)
            require(np.array_equal(native.centers_from_indices(indices, origin, resolution), xyz),
                    'PCD contains a point that is not an exact native float32 center')
            keys[start:end] = native.pack(indices, sizes)
            del xyz, indices
        keys.sort()
        require(len(keys) < 2 or np.all(keys[1:] != keys[:-1]), 'Duplicate occupied map voxels')
        return keys, info
    finally:
        del cloud
        buffer.close()
        if pcd is not None:
            pcd._mmap.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    require(not args.output.exists(), 'Refusing to overwrite an evaluation directory')
    initial_oom = oom_count()
    root = args.experiment.resolve()
    experiment_path = root / 'experiment_manifest.json'
    experiment = read_json(experiment_path)
    specs, binaries = validate_manifest(experiment, root)
    params_path = resolve_from(root, experiment['baseline_params'])
    prepared = yaml.safe_load(params_path.read_text())
    require(prepared['map_res_min'] == experiment['map_resolution_m'] == 0.1
            and prepared['FOV_depth'] == experiment['occupied_insertion_range_m'] == 50.0
            and prepared['point_frame'] == prepared['fixed_frame'] == 'world'
            and prepared['sliding_en'] is False, 'Unexpected prepared map settings')
    environment = np.asarray(prepared['environment'], dtype=np.float32)
    require(environment.shape == (6,) and np.isfinite(environment).all(), 'Invalid map bounds')
    origin, resolution = environment[:3], np.float32(prepared['map_res_min'])
    sizes = np.ceil((environment[3:] - origin) / resolution).astype(np.int64)
    require(np.all(sizes > 0) and math.prod(map(int, sizes)) <= np.iinfo(np.int64).max // 2,
            'Invalid or overflowing native grid')
    manifest, input_path, dataset, poses, bag_path, bag_hash = shared.validate_inputs(experiment, root)
    require(experiment['timestamp_policy'] == manifest['timestamp_policy'], 'Timestamp policy changed')
    no_oom(initial_oom)
    models = [validate_metadata(s, experiment, root, prepared, manifest, binaries) for s in specs]
    configs = [{k: v for k, v in m['config'].items()
                if k not in ('log_name', 'stale_score_threshold')} for m in models]
    require(all(c == configs[0] for c in configs), 'Variants differ beyond score threshold/log path')
    gt_path = dataset / 'gt_cloud.pcd'
    require(resolve_from(root, experiment['gt_pcd']) == gt_path, 'GT path differs from manifest pin')
    gt_hash = native.sha256(gt_path)
    require(gt_hash == experiment['gt_sha256'], 'GT SHA256 differs from manifest pin')
    # Aggregate before retaining any final map. This audited helper preserves
    # the number of original points for each voxel and each GT class.
    gt_keys, static, dynamic, totals = shared.aggregate_gt(gt_path, origin, resolution, sizes)
    gc.collect()
    no_oom(initial_oom)
    mask = np.ones(len(gt_keys), dtype=bool)
    coverage = {'full_provided_gt': {
        'gt_points': int(totals.sum()), 'static_points': int(totals[0]),
        'dynamic_points': int(totals[1]), 'gt_voxels': len(gt_keys),
        'mixed_label_voxels': int(np.count_nonzero((static > 0) & (dynamic > 0))),
        'percent_of_full_gt_points': 100.0, 'percent_of_full_static': 100.0,
        'percent_of_full_dynamic': 100.0,
    }}
    rows = []
    for model in models:
        no_oom(initial_oom)
        path, config = model['path'], model['config']
        keys, snapshot = snapshot_keys(path, model['point_count'], manifest['frames'][-1]['stamp_ns'],
                                       origin, resolution, sizes, initial_oom)
        occupied = native.in_sorted_keys(gt_keys, keys)
        model['map_sha256'] = native.sha256(path)
        model['snapshot_bag_sha256'] = native.sha256(path.with_suffix('.bag'))
        model['snapshot_validation'] = snapshot
        rows.append(dict({
            'method': model['name'], 'algorithm': ALGORITHM, 'role': 'variant',
            'scope': 'full_provided_gt', 'primary_scope': True,
            'removal_check_range_m': config['stale_check_range'],
            'score_threshold': config['stale_score_threshold'],
            'margin_m': config['stale_depth_margin'], 'insertion_range_m': config['FOV_depth'],
            'final_map_voxels': len(keys), 'map_pcd': str(path), 'map_sha256': model['map_sha256'],
        }, **shared.score_scope(occupied, static, dynamic, mask)))
        print('Scored {}: {:,} native voxels'.format(model['name'], len(keys)), flush=True)
        del keys, occupied
        gc.collect()
    no_oom(initial_oom)
    protocol = {
        'primary_scope': 'Every supplied GT point; no range or visibility mask',
        'supplemental_scope': None, 'method_specific_roi': False,
        'algorithm': ALGORITHM, 'threshold_parameter': 'stale_score_threshold',
        'threshold_semantics': 'Accumulated direction-normalized ray-length evidence; not an integer scan count',
        'mapping_evidence_weight': '(ray_exit-ray_entry)/min_axis(voxel_side/abs(world_ray_direction)); full limiting slab gives exactly 1',
        'query': 'GT XYZ quantized to final native occupied voxels; no nearest-neighbor tolerance',
        'weighting': 'Every original GT point counts, including repeats and both classes in mixed voxels; mapping ray weights do not weight evaluation points',
        'labels': {'0': 'static', '1': 'dynamic'},
        'confusion_positive_class': 'Dynamic: final occupied voxel absent',
        'absence_caveat': 'Absence combines deleted and never-inserted points; it is not a deletion-event count',
        'unlabeled_empty_space': 'Excluded; no inferred free-space true negatives',
        'formulas_percent': {'SA': '100*TN/(TN+FP)', 'DA': '100*TP/(TP+FN)',
                             'AA': 'sqrt(SA*DA)', 'HA': '2*SA*DA/(SA+DA), zero if both zero'},
        'quantization': 'Native float32 grid operations; final half-resolution addition in double then float32',
        'grid_origin_float32': origin.tolist(), 'resolution_float32': float(resolution),
        'grid_sizes': sizes.tolist(),
    }
    report = {
        'status': 'complete', 'algorithm': ALGORITHM, 'protocol': protocol,
        'source': {
            'experiment_manifest': str(experiment_path), 'experiment_manifest_sha256': native.sha256(experiment_path),
            'input_manifest': str(input_path), 'input_manifest_sha256': native.sha256(input_path),
            'baseline_params': str(params_path), 'baseline_params_sha256': native.sha256(params_path),
            'canonical_bag': str(bag_path), 'canonical_bag_sha256': bag_hash,
            'gt_pcd': str(gt_path), 'gt_sha256': gt_hash,
            'scan_count': manifest['scan_count'], 'first_frame': manifest['first_frame'],
            'last_frame': manifest['last_frame'], 'final_stamp_ns': manifest['frames'][-1]['stamp_ns'],
            'frame_id': 'world', 'timestamp_policy': manifest['timestamp_policy'],
            'sensor_positions_float32': poses.tolist(), 'all_scan_hashes_verified': True,
            'canonical_xyz_and_poses_verified': True, 'canonical_intensities_verified_zero': True,
            'script': str(Path(__file__).resolve()), 'script_sha256': native.sha256(__file__),
            'shared_helpers': str(Path(shared.__file__).resolve()), 'shared_helpers_sha256': native.sha256(shared.__file__),
            'native_helpers': str(Path(native.__file__).resolve()), 'native_helpers_sha256': native.sha256(native.__file__),
            'snapshot_helpers': str(Path(snapshots.__file__).resolve()), 'snapshot_helpers_sha256': native.sha256(snapshots.__file__),
        },
        'exact_method_settings_and_provenance': [{k: v for k, v in m.items() if k != 'path'} for m in models],
        'coverage': coverage, 'results': rows,
        'memory_policy': {'maps_held_at_once': 1, 'snapshot_chunk_points': CHUNK_POINTS,
                          'gt_aggregation': 'Original-point int64 encoding and class-count aggregation once, before maps',
                          'peak_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024},
        'oom_kill_before': initial_oom, 'oom_kill_after': oom_count(),
        'checks': ['source/canonical hashes, exact world XYZ/poses and zero mapper intensity',
                   'all scan acknowledgments and final input timestamp',
                   'weighted score settings, explicit new executable/library hashes and recorded linkage',
                   'actual snapshot and PCD XYZ/order, native float32 centers and unique voxels',
                   'whole-GT original-point denominators shared by all variants'],
    }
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
