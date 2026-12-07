#!/usr/bin/env python3
"""Validate a completed three-count sweep and summarize final voxel sets."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import numpy as np
import yaml


def cloud_keys(path, params):
    with path.open('rb') as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('Missing PCD DATA header')
            parts = line.decode('ascii').split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        assert header['FIELDS'] == ['x', 'y', 'z']
        assert header['DATA'] == ['binary'] and header['SIZE'] == ['4'] * 3
        xyz = np.frombuffer(stream.read(), dtype='<f4').reshape(-1, 3)
    assert len(xyz) == int(header['POINTS'][0]) and np.isfinite(xyz).all()
    bounds = np.asarray(params['environment'])
    res = params['map_res_min']
    indices = (xyz - bounds[:3] - res / 2) / res
    assert np.max(np.abs(indices - np.rint(indices))) < 1e-3
    indices = np.rint(indices).astype(np.int64)
    sizes = np.ceil((bounds[3:] - bounds[:3]) / res).astype(np.int64)
    assert (indices >= 0).all() and (indices < sizes).all()
    keys = (indices[:, 0] * sizes[1] + indices[:, 1]) * sizes[2] + indices[:, 2]
    unique = np.unique(keys)
    assert len(unique) == len(keys), 'Duplicate native voxel centers'
    return unique


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    args = parser.parse_args()
    root = args.output_dir
    experiment = json.loads((root / 'experiment_manifest.json').read_text())
    baseline_params = yaml.safe_load(Path(experiment['baseline_params']).read_text())
    manifest = json.loads(Path(experiment['input_manifest']).read_text())
    assert hashlib.sha256(Path(experiment['input_bag']).read_bytes()).hexdigest() == experiment['input_bag_sha256']
    baseline_keys = cloud_keys(Path(experiment['baseline_final_map']), baseline_params)
    baseline_meta = json.loads(Path(experiment['baseline_final_map']).with_suffix('.json').read_text())
    expected_stamp = manifest['frames'][-1]['stamp_ns']
    assert baseline_meta['stamp_ns'] == expected_stamp
    rows, common_params, common_hashes = [], None, None
    for count in experiment['counts']:
        variant = root / 'count_{}'.format(count)
        params = yaml.safe_load((variant / 'effective_params.yaml').read_text())
        assert params['stale_remove_en'] is True
        assert params['stale_depth_margin'] == 0.10
        assert params['stale_miss_threshold'] == count
        assert params['stale_check_range'] == 10.0
        assert params['stale_reset_seconds'] == 5.0
        for key, value in baseline_params.items():
            assert params[key] == value, 'Baseline setting changed: {}'.format(key)
        comparison_params = {k: v for k, v in params.items() if k not in ('log_name', 'stale_miss_threshold')}
        hashes = [line.split()[0] for line in (variant / 'binary_sha256.txt').read_text().splitlines()]
        if common_params is None:
            common_params, common_hashes = comparison_params, hashes
        assert common_params == comparison_params and common_hashes == hashes
        feed = json.loads((variant / 'dynamic_final.bag.json').read_text())
        exported = json.loads((variant / 'dynamic_final.json').read_text())
        assert feed['processed_scans'] == manifest['scan_count'] == 141
        assert feed['last_scan_stamp_ns'] == expected_stamp == exported['stamp_ns']
        assert feed['max_cloud_odom_gap_ms'] == 0
        assert feed['frame_id'] == exported['frame_id'] == baseline_meta['frame_id']
        keys = cloud_keys(variant / 'dynamic_final.pcd', params)
        assert len(keys) == feed['final_voxel_messages'] == exported['point_count']
        baseline_only = len(np.setdiff1d(baseline_keys, keys, assume_unique=True))
        variant_only = len(np.setdiff1d(keys, baseline_keys, assume_unique=True))
        log = (variant / 'dmap.log').read_text()
        stale = re.findall(r'\[StaleVoxel\] .*?removed=(\d+),?\s+update=([0-9.]+)ms', log)
        assert len(stale) == 141, 'Missing per-scan dynamic-stage statistics'
        assert sum(int(item[0]) for item in stale) > 0, 'No deletion occurred'
        timing = np.loadtxt(variant / 'timing.csv', delimiter=',', skiprows=1)
        assert timing.shape == (141, 5)
        rows.append({'count': count, 'margin_m': params['stale_depth_margin'],
                     'processed_scans': feed['processed_scans'], 'final_voxels': len(keys),
                     'baseline_voxels': len(baseline_keys), 'baseline_only_voxels': baseline_only,
                     'variant_only_voxels': variant_only,
                     'net_reduction_percent': 100 * (len(baseline_keys) - len(keys)) / len(baseline_keys),
                     'deletion_events_across_scans': sum(int(item[0]) for item in stale),
                     'mean_update_ms': float(timing[:, 0].mean()),
                     'mean_stale_stage_ms': float(np.mean([float(item[1]) for item in stale])),
                     'map_pcd': str((variant / 'dynamic_final.pcd').resolve()),
                     'preview_png': str((variant / 'dynamic_final.png').resolve())})
    with (root / 'comparison.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = {'status': 'complete', 'results': rows,
              'checks': ['all three runs acknowledged all 141 input scans',
                         'identical input bag hash and baseline spatial settings',
                         'only miss threshold varies between dynamic variants, excluding log paths',
                         'identical improved executable and library hashes',
                         'matched final stamps and coordinate frame',
                         'finite unique points on the same 0.1m voxel lattice',
                         'dynamic deletion stage ran on all scans'],
              'interpretation': 'Final voxel differences are not GT accuracy or cumulative deletion events. SA/DA not evaluated. Native voxel-center exports.',
              'timing_scope': 'Single-run diagnostics only; not a controlled runtime benchmark.'}
    (root / 'comparison.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
