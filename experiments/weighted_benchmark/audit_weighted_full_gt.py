#!/usr/bin/env python3
"""Independent streaming audit of the four weighted maps against full AV2 GT."""
import argparse
import csv
import gc
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import time

import numpy as np
import yaml

LEGACY = Path(__file__).resolve().parents[1] / 'kitti_benchmark'
sys.path.insert(0, str(LEGACY))
import audit_full_gt as native_audit

require = native_audit.require
resolve = native_audit.resolve
digest = native_audit.digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--evaluation', type=Path)
    parser.add_argument('--chunk-points', type=int, default=250_000)
    args = parser.parse_args()
    require(1 <= args.chunk_points <= 1_000_000, 'Invalid chunk size')
    started, initial_oom = time.monotonic(), native_audit.oom_count()
    root = args.experiment.resolve()
    evaluation = (args.evaluation or root / 'evaluation').resolve()
    output = evaluation / 'independent_validation.json'
    require(not output.exists(), 'Refusing to replace an existing audit')
    manifest_path = root / 'experiment_manifest.json'
    manifest = json.loads(manifest_path.read_text())
    require(manifest['algorithm'] == 'ray_length_weighted_free_evidence', 'Wrong algorithm')
    require(manifest['score_thresholds'] == [1.0, 1.5, 2.0, 2.5], 'Wrong score thresholds')
    require(manifest['stale_check_ranges_m'] == [20.0]
            and manifest['stale_depth_margin_m'] == 0.20, 'Wrong range or margin')
    params_path = resolve(root, manifest['baseline_params'])
    input_path = resolve(root, manifest['input_manifest'])
    params = yaml.safe_load(params_path.read_text())
    source_input = json.loads(input_path.read_text())
    primary_path, csv_path = evaluation / 'metrics.json', evaluation / 'metrics.csv'
    primary = json.loads(primary_path.read_text())
    require(primary['status'] == 'complete' and primary['algorithm'] == manifest['algorithm'],
            'Primary result incomplete or wrong algorithm')
    source = primary['source']
    for key, path in [('experiment_manifest', manifest_path), ('input_manifest', input_path),
                      ('baseline_params', params_path)]:
        require(Path(source[key]).resolve() == path and source[key + '_sha256'] == digest(path),
                'Primary source changed: ' + key)
    require(source['scan_count'] == source_input['scan_count'] == manifest['scan_count'] == 575
            and source['final_stamp_ns'] == source_input['frames'][-1]['stamp_ns']
            and source['frame_id'] == params['fixed_frame'] == 'world'
            and source['canonical_bag_sha256'] == manifest['input_bag_sha256'],
            'Input count/stamps/frame/hash mismatch')
    gt_path = resolve(root, manifest['gt_pcd'])
    require(gt_path == resolve(input_path.parent, source_input['source_dataset']) / 'gt_cloud.pcd'
            and Path(source['gt_pcd']).resolve() == gt_path
            and source['gt_sha256'] == manifest['gt_sha256'], 'GT provenance mismatch')
    coverage = primary['coverage']['full_provided_gt']
    expected_totals = (coverage['static_points'], coverage['dynamic_points'])
    require(sum(expected_totals) == coverage['gt_points'] and all(v > 0 for v in expected_totals),
            'Invalid GT denominators')
    environment = np.asarray(params['environment'], dtype=np.float32)
    origin, resolution = environment[:3], np.float32(params['map_res_min'])
    sizes = np.ceil((environment[3:] - origin) / resolution).astype(np.int64)
    require(params['map_res_min'] == manifest['map_resolution_m'] == 0.1
            and params['FOV_depth'] == manifest['occupied_insertion_range_m'] == 50.0
            and np.all(sizes > 0), 'Grid mismatch')
    protocol = primary['protocol']
    require(protocol['method_specific_roi'] is False
            and protocol['grid_origin_float32'] == origin.tolist()
            and protocol['resolution_float32'] == float(resolution)
            and protocol['grid_sizes'] == sizes.tolist()
            and protocol['labels'] == {'0': 'static', '1': 'dynamic'},
            'Primary protocol mismatch')
    with csv_path.open(newline='') as stream:
        csv_rows = list(csv.DictReader(stream))
    json_rows = primary['results']
    names = [v['name'] for v in manifest['variants']]
    require(len(names) == len(set(names)) == 4, 'Invalid variant names')
    rows_by_name = []
    for rows in (csv_rows, json_rows):
        indexed = {row['method']: row for row in rows}
        require(len(indexed) == len(rows) == len(names) and set(indexed) == set(names),
                'Primary results differ from requested variants')
        rows_by_name.append(indexed)
    report_rows, max_key_bytes = [], 0
    grid = (origin, resolution, sizes)
    for variant in manifest['variants']:
        native_audit.no_oom(initial_oom)
        name = variant['name']
        threshold = variant['score_threshold']
        directory = resolve(root, variant['directory'])
        map_path = directory / 'dynamic_final.pcd'
        rows = [indexed[name] for indexed in rows_by_name]
        effective = yaml.safe_load((directory / 'effective_params.yaml').read_text())
        require('stale_miss_threshold' not in effective
                and effective['stale_remove_en'] is True
                and effective['stale_score_threshold'] == threshold
                and effective['stale_check_range'] == variant['range_m'] == 20.0
                and effective['stale_depth_margin'] == 0.20
                and effective['stale_reset_seconds'] == 5.0,
                'Weighted settings mismatch: ' + name)
        for row in rows:
            require(row['scope'] == 'full_provided_gt'
                    and row['algorithm'] == manifest['algorithm']
                    and float(row['score_threshold']) == threshold
                    and float(row['removal_check_range_m']) == 20.0
                    and float(row['margin_m']) == 0.20
                    and Path(row['map_pcd']).resolve() == map_path,
                    'Primary settings or map path mismatch: ' + name)
        require(rows[0]['map_sha256'] == rows[1]['map_sha256']
                and int(rows[0]['final_map_voxels']) == int(rows[1]['final_map_voxels']),
                'Primary CSV/JSON map disagreement: ' + name)
        keys = native_audit.read_map(map_path, int(rows[0]['final_map_voxels']),
                                     rows[0]['map_sha256'], grid, args.chunk_points, initial_oom)
        max_key_bytes = max(max_key_bytes, keys.nbytes)
        integer_counts, scores = native_audit.score_gt(
            gt_path, manifest['gt_sha256'], expected_totals, keys, grid,
            args.chunk_points, initial_oom, name)
        for row in rows:
            require(all(int(row[k]) == v for k, v in integer_counts.items()),
                    'Pointwise confusion mismatch: ' + name)
            require(all(math.isclose(float(row[k]), v, rel_tol=0, abs_tol=1e-12)
                        for k, v in scores.items()), 'Score formula mismatch: ' + name)
        report_rows.append({'method': name, 'score_threshold': threshold,
                            'final_map_voxels': len(keys), **integer_counts, **scores})
        print('Independently verified ' + name, flush=True)
        del keys
        gc.collect()
    native_audit.no_oom(initial_oom)
    report = {'status': 'passed', 'algorithm': manifest['algorithm'],
              'method': 'Independent streaming pointwise GT occupancy audit',
              'whole_provided_gt': True, 'roi_applied': False, 'maps_held_at_once': 1,
              'gt_points': sum(expected_totals), 'static_points': expected_totals[0],
              'dynamic_points': expected_totals[1], 'gt_sha256': manifest['gt_sha256'],
              'all_integer_confusions_exact': True, 'score_absolute_tolerance': 1e-12,
              'primary_csv_sha256': digest(csv_path), 'primary_json_sha256': digest(primary_path),
              'experiment_manifest_sha256': digest(manifest_path),
              'script_sha256': digest(Path(__file__)), 'chunk_points': args.chunk_points,
              'max_map_keys_bytes': max_key_bytes, 'oom_kill_before': initial_oom,
              'oom_kill_after': native_audit.oom_count(),
              'elapsed_seconds': time.monotonic() - started, 'results': report_rows}
    with output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print('Independent weighted full-GT audit passed', flush=True)


if __name__ == '__main__':
    main()
