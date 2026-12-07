#!/usr/bin/env python3
"""Independently audit completed native-occupancy scores against every GT point.

Usage: audit_full_gt.py EXPERIMENT_ROOT [--evaluation EVALUATION_DIRECTORY]
Run only after mapping and primary evaluation finish, under stop_on_oom.py.
One map's sorted keys and fixed-size point chunks are held in memory. GT points
are never aggregated or reweighted. No primary-evaluator helpers are imported.
Optional experiment gt_sha256 and gt_pcd fields pin the original GT reference.
"""
import argparse
import csv
import gc
import hashlib
import json
import math
from pathlib import Path
import re
import time

import numpy as np
import yaml


def require(condition, message):
    if not condition:
        raise ValueError(message)


def resolve(root, path):
    path = Path(path)
    return (path if path.is_absolute() else root / path).resolve()


def read_json(path):
    return json.loads(path.read_text())


def positive_finite(value, description):
    require(type(value) in (int, float) and math.isfinite(value) and value > 0,
            description + ' must be a positive finite number')
    return value


def oom_count():
    for line in Path('/proc/vmstat').read_text().splitlines():
        key, value = line.split()
        if key == 'oom_kill':
            return int(value)
    raise RuntimeError('Cannot read kernel OOM counter')


def no_oom(initial):
    require(oom_count() == initial, 'New OOM detected: stop immediately; no retry')


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            result.update(block)
    return result.hexdigest()


def read_header(stream, path, fields):
    header, raw = {}, bytearray()
    while True:
        line = stream.readline()
        require(bool(line), 'Missing PCD DATA header: ' + str(path))
        raw.extend(line)
        words = line.decode('ascii').split()
        if not words or words[0].startswith('#'):
            continue
        header[words[0]] = words[1:]
        if words[0] == 'DATA':
            break
    expected = {'FIELDS': fields, 'SIZE': ['4'] * len(fields),
                'TYPE': ['F'] * len(fields), 'COUNT': ['1'] * len(fields),
                'HEIGHT': ['1'], 'DATA': ['binary']}
    require(all(header.get(k) == v for k, v in expected.items()),
            'Unsupported PCD layout: ' + str(path))
    count = int(header['POINTS'][0])
    require(count >= 0 and int(header['WIDTH'][0]) == count
            and path.stat().st_size == len(raw) + count * 4 * len(fields),
            'PCD count/payload mismatch: ' + str(path))
    return count, bytes(raw)


def indices_and_keys(xyz, origin, resolution, sizes):
    # Both operands are float32: subtraction and division precede floor in
    # native precision. The integer key is an exact encoding, not a hash.
    indices = np.floor((xyz - origin) / resolution).astype(np.int64)
    require(bool(((indices >= 0) & (indices < sizes)).all()),
            'XYZ lies outside the recorded native map bounds')
    keys = (indices[:, 0] * (sizes[1] * sizes[2])
            + indices[:, 1] * sizes[2] + indices[:, 2])
    return indices, keys


def read_map(path, expected_count, expected_hash, grid, chunk, initial_oom):
    origin, resolution, sizes = grid
    with path.open('rb') as stream:
        count, raw = read_header(stream, path, ['x', 'y', 'z'])
        require(count == expected_count, 'Native map count differs from primary result')
        hasher = hashlib.sha256(raw)
        keys = np.empty(count, dtype=np.int64)
        for start in range(0, count, chunk):
            no_oom(initial_oom)
            size = min(chunk, count - start)
            block = stream.read(size * 12)
            require(len(block) == size * 12, 'Truncated native map')
            hasher.update(block)
            xyz = np.frombuffer(block, dtype='<f4').reshape(size, 3)
            require(bool(np.isfinite(xyz).all()), 'Nonfinite native map center')
            indices, packed = indices_and_keys(xyz, origin, resolution, sizes)
            # Native multiplication/addition are float32. The final half-cell
            # addition is double precision, then stored back into float32.
            base = indices.astype(np.float32) * resolution + origin
            reconstructed = (base.astype(np.float64)
                             + float(resolution) / 2.0).astype(np.float32)
            require(np.array_equal(xyz, reconstructed),
                    'Exported XYZ is not an exact native float32 center')
            keys[start:start + size] = packed
        require(stream.read(1) == b'', 'Trailing map payload')
    require(hasher.hexdigest() == expected_hash, 'Actual native map SHA256 changed')
    keys.sort()
    require(len(keys) < 2 or bool(np.all(keys[1:] != keys[:-1])),
            'Native map contains duplicate occupied voxels')
    no_oom(initial_oom)
    return keys


def score_gt(path, expected_hash, expected_totals, keys, grid, chunk, initial_oom, name):
    origin, resolution, sizes = grid
    totals, occupied = np.zeros(2, dtype=np.int64), np.zeros(2, dtype=np.int64)
    with path.open('rb') as stream:
        count, raw = read_header(stream, path, ['x', 'y', 'z', 'intensity'])
        require(count == sum(expected_totals), 'GT point count differs from primary coverage')
        hasher = hashlib.sha256(raw)
        next_progress = 5_000_000
        for start in range(0, count, chunk):
            no_oom(initial_oom)
            size = min(chunk, count - start)
            block = stream.read(size * 16)
            require(len(block) == size * 16, 'Truncated GT payload')
            hasher.update(block)
            points = np.frombuffer(block, dtype='<f4').reshape(size, 4)
            require(bool(np.isfinite(points).all())
                    and bool(np.all((points[:, 3] == 0) | (points[:, 3] == 1))),
                    'GT contains nonfinite values or nonbinary labels')
            labels = points[:, 3].astype(np.int64)
            totals += np.bincount(labels, minlength=2)
            _, query = indices_and_keys(points[:, :3], origin, resolution, sizes)
            if len(keys):
                positions = np.searchsorted(keys, query)
                hit = ((positions < len(keys))
                       & (keys[np.minimum(positions, len(keys) - 1)] == query))
                occupied += np.bincount(labels[hit], minlength=2)
            done = start + size
            if done >= next_progress or done == count:
                print('{}: {:,}/{:,} original GT points checked'.format(name, done, count),
                      flush=True)
                next_progress = (done // 5_000_000 + 1) * 5_000_000
        require(stream.read(1) == b'', 'Trailing GT payload')
    require(hasher.hexdigest() == expected_hash, 'Actual GT SHA256 differs from pinned reference')
    require(tuple(map(int, totals)) == expected_totals, 'GT class denominators changed')
    static, dynamic = map(int, totals)
    require(static > 0 and dynamic > 0, 'Both GT classes are required')
    tn, fn = map(int, occupied)
    fp, tp = static - tn, dynamic - fn
    integer_counts = {
        'static_total': static, 'static_retained': tn, 'static_missing': fp,
        'dynamic_total': dynamic, 'dynamic_remaining': fn, 'dynamic_removed': tp,
        'TP_dynamic_absent': tp, 'FP_static_absent': fp,
        'TN_static_occupied': tn, 'FN_dynamic_occupied': fn,
        'evaluated_gt_points': static + dynamic,
    }
    sa, da = 100.0 * tn / static, 100.0 * tp / dynamic
    scores = {'SA_percent': sa, 'DA_percent': da, 'AA_percent': math.sqrt(sa * da),
              'HA_percent': 2.0 * sa * da / (sa + da) if sa + da else 0.0}
    return integer_counts, scores


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--evaluation', type=Path,
                        help='Evaluation directory or metrics.json/metrics.csv; default EXPERIMENT/evaluation')
    parser.add_argument('--output', type=Path,
                        help='New audit JSON path; default EVALUATION/independent_validation.json')
    parser.add_argument('--chunk-points', type=int, default=250_000)
    args = parser.parse_args()
    require(1 <= args.chunk_points <= 1_000_000, 'Chunk size must be between 1 and 1,000,000 points')
    started, initial_oom = time.monotonic(), oom_count()
    root = args.experiment.resolve()
    evaluation = (args.evaluation or root / 'evaluation').resolve()
    if evaluation.name in ('metrics.json', 'metrics.csv'):
        evaluation = evaluation.parent
    output = (args.output or evaluation / 'independent_validation.json').resolve()
    require(not output.exists(), 'Refusing to overwrite independent validation')
    manifest_path = root / 'experiment_manifest.json'
    manifest = read_json(manifest_path)
    params_path = resolve(root, manifest['baseline_params'])
    input_path = resolve(root, manifest['input_manifest'])
    params, source_input = yaml.safe_load(params_path.read_text()), read_json(input_path)
    primary_path, csv_path = evaluation / 'metrics.json', evaluation / 'metrics.csv'
    primary = read_json(primary_path)
    require(primary['status'] == 'complete', 'Primary evaluation is not complete')
    source = primary['source']
    for key, path in [('experiment_manifest', manifest_path), ('input_manifest', input_path),
                      ('baseline_params', params_path)]:
        require(Path(source[key]).resolve() == path
                and source[key + '_sha256'] == digest(path), 'Primary source provenance changed: ' + key)
    require(source['scan_count'] == source_input['scan_count'] == manifest['scan_count']
            == len(source_input['frames']) > 0
            and source['final_stamp_ns'] == source_input['frames'][-1]['stamp_ns']
            and source['frame_id'] == params['fixed_frame'] == params['point_frame'] == 'world'
            and source['canonical_bag_sha256'] == manifest['input_bag_sha256'],
            'Input extent/frame/canonical hash differs from primary provenance')
    gt_path = resolve(input_path.parent, source_input['source_dataset']) / 'gt_cloud.pcd'
    require(Path(source['gt_pcd']).resolve() == gt_path, 'Primary GT path differs from the source dataset')
    gt_hash = source['gt_sha256']
    require(isinstance(gt_hash, str) and re.fullmatch(r'[0-9a-f]{64}', gt_hash), 'Invalid primary GT digest')
    pinned = {}
    for field in ('gt_sha256', 'source_gt_sha256'):
        if field in manifest:
            require(manifest[field] == gt_hash, 'Primary GT SHA differs from manifest ' + field)
            pinned[field] = manifest[field]
    if 'gt_pcd' in manifest:
        require(resolve(root, manifest['gt_pcd']) == gt_path, 'Manifest pins a different GT path')
    coverage = primary['coverage']['full_provided_gt']
    expected_totals = (coverage['static_points'], coverage['dynamic_points'])
    require(all(type(v) is int and v > 0 for v in expected_totals)
            and sum(expected_totals) == coverage['gt_points'], 'Invalid primary GT denominators')
    margin = positive_finite(manifest['stale_depth_margin_m'], 'Declared margin')
    resolution_value = positive_finite(manifest['map_resolution_m'], 'Map resolution')
    insertion = positive_finite(manifest['occupied_insertion_range_m'], 'Insertion range')
    require(params['map_res_min'] == resolution_value and params['FOV_depth'] == insertion,
            'Prepared grid settings differ from manifest')
    environment = np.asarray(params['environment'], dtype=np.float32)
    require(environment.shape == (6,) and bool(np.isfinite(environment).all()), 'Invalid environment bounds')
    origin, resolution = environment[:3], np.float32(resolution_value)
    require(np.isfinite(resolution) and resolution > 0, 'Resolution is not representable as a positive float32')
    sizes = np.ceil((environment[3:] - origin) / resolution).astype(np.int64)
    require(bool((sizes > 0).all()) and math.prod(map(int, sizes)) < np.iinfo(np.int64).max,
            'Invalid or overflowing native grid configuration')
    protocol = primary['protocol']
    require(protocol['grid_origin_float32'] == origin.tolist()
            and protocol['resolution_float32'] == float(resolution)
            and protocol['grid_sizes'] == sizes.tolist()
            and protocol['labels'] == {'0': 'static', '1': 'dynamic'}
            and protocol['method_specific_roi'] is False,
            'Primary protocol differs from the native full-GT protocol')
    grid = (origin, resolution, sizes)
    with csv_path.open(newline='') as stream:
        csv_rows = list(csv.DictReader(stream))
    json_rows, variants = primary['results'], manifest['variants']
    require(isinstance(variants, list) and len(variants) > 0, 'Expected nonempty manifest variants')
    names = [v['name'] for v in variants]
    require(len(set(names)) == len(names), 'Duplicate manifest variant names')
    rows_by_name = []
    for rows in (csv_rows, json_rows):
        indexed = {row['method']: row for row in rows}
        require(len(indexed) == len(rows) == len(names) and set(indexed) == set(names),
                'Primary result methods differ from requested variants')
        rows_by_name.append(indexed)
    results, map_hashes, maximum_keys_bytes = [], {}, 0
    for variant in variants:
        no_oom(initial_oom)
        name = variant['name']
        radius = positive_finite(variant['range_m'], 'Removal range')
        count = variant['count']
        require(type(count) is int and count > 0, 'Miss count must be a positive integer')
        directory = resolve(root, variant['directory'])
        map_path = directory / 'dynamic_final.pcd'
        rows = [indexed[name] for indexed in rows_by_name]
        for row in rows:
            require(row['scope'] == 'full_provided_gt'
                    and float(row['removal_check_range_m']) == radius
                    and int(row['miss_count']) == count and float(row['margin_m']) == margin
                    and float(row['insertion_range_m']) == insertion
                    and Path(row['map_pcd']).resolve() == map_path,
                    'Primary scope/settings/map path mismatch: ' + name)
        require(rows[0]['map_sha256'] == rows[1]['map_sha256']
                and int(rows[0]['final_map_voxels']) == rows[1]['final_map_voxels'],
                'CSV and JSON disagree on the native map')
        effective = yaml.safe_load((directory / 'effective_params.yaml').read_text())
        require(effective['stale_remove_en'] is True
                and effective['stale_depth_margin'] == margin
                and effective['stale_check_range'] == radius
                and effective['stale_miss_threshold'] == count
                and effective['map_res_min'] == resolution_value
                and effective['FOV_depth'] == insertion,
                'Actual run settings differ from scored settings: ' + name)
        keys = read_map(map_path, int(rows[0]['final_map_voxels']), rows[0]['map_sha256'],
                        grid, args.chunk_points, initial_oom)
        maximum_keys_bytes = max(maximum_keys_bytes, keys.nbytes)
        print('Validated native centers: {} ({:,} voxels)'.format(name, len(keys)), flush=True)
        integer_counts, scores = score_gt(gt_path, gt_hash, expected_totals, keys, grid,
                                         args.chunk_points, initial_oom, name)
        for row in rows:
            require(all(int(row[k]) == v for k, v in integer_counts.items()),
                    'Direct pointwise confusion differs from primary result: ' + name)
            require(all(math.isclose(float(row[k]), v, rel_tol=0, abs_tol=1e-12)
                        for k, v in scores.items()), 'Score formula mismatch: ' + name)
        results.append(dict(method=name, removal_check_range_m=radius, miss_count=count,
                            margin_m=margin, **integer_counts, **scores))
        map_hashes[name] = rows[0]['map_sha256']
        del keys
        gc.collect()
    no_oom(initial_oom)
    report = {
        'status': 'passed', 'method': 'Independent streaming direct-per-point native occupancy; no GT aggregation',
        'experiment': str(root), 'evaluation': str(evaluation),
        'chunk_points': args.chunk_points, 'maps_held_at_once': 1,
        'whole_provided_gt': True, 'roi_applied': False,
        'gt_points': sum(expected_totals), 'static_points': expected_totals[0],
        'dynamic_points': expected_totals[1], 'gt_pcd': str(gt_path), 'gt_sha256': gt_hash,
        'manifest_gt_hash_pins_checked': pinned,
        'all_native_centers_exact_float32': True, 'all_map_voxels_unique': True,
        'all_integer_confusions_exact': True, 'score_absolute_tolerance': 1e-12,
        'map_sha256': map_hashes, 'primary_csv_sha256': digest(csv_path),
        'primary_json_sha256': digest(primary_path),
        'experiment_manifest_sha256': digest(manifest_path), 'script_sha256': digest(Path(__file__)),
        'max_map_keys_bytes': maximum_keys_bytes, 'oom_kill_before': initial_oom,
        'oom_kill_after': oom_count(), 'elapsed_seconds': time.monotonic() - started,
        'results': results,
    }
    with output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'status': 'passed', 'elapsed_seconds': report['elapsed_seconds'],
                      'output': str(output), 'results': results}, indent=2), flush=True)


if __name__ == '__main__':
    main()
