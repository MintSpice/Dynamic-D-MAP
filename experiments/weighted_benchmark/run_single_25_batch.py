#!/usr/bin/env python3
"""Run and evaluate weighted variants strictly sequentially; never retry."""
import argparse
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
LEGACY = REPO / 'experiments/kitti_benchmark'


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(4 << 20), b''):
            value.update(block)
    return value.hexdigest()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    args = parser.parse_args()
    root = args.experiment.resolve()
    manifest = json.loads((root / 'experiment_manifest.json').read_text())
    require(manifest['algorithm'] == 'ray_length_weighted_free_evidence', 'Not a weighted experiment')
    require(manifest['execution']['jobs'] == 1, 'Only one mapper at a time is allowed')
    variants = manifest['variants']
    require(variants and len({v['name'] for v in variants}) == len(variants), 'Invalid variants')
    require(len({v['score_threshold'] for v in variants}) == len(variants)
            and [v['score_threshold'] for v in variants] == manifest['score_thresholds'],
            'Requested threshold order differs from variants')
    require({v['range_m'] for v in variants} == set(manifest['stale_check_ranges_m']),
            'Requested ranges differ from variants')
    for v in variants:
        for key in ('score_threshold', 'range_m'):
            require(type(v[key]) in (int, float) and math.isfinite(v[key]) and v[key] > 0,
                    'Invalid ' + key)
        directory = Path(v['directory']).resolve()
        require(directory.parent == root and directory.name == v['name'] and not directory.exists(),
                'Output must be a new named directory in the experiment')
    require(sha256(manifest['input_bag']) == manifest['input_bag_sha256'], 'Canonical bag changed')
    for key in ('baseline_params', 'input_manifest', 'weighted_validation', 'snapshot_build_provenance'):
        require(sha256(manifest[key]) == manifest[key + '_sha256'], key + ' changed')
    for key in ('dynamic_binaries_sha256', 'runner_sha256'):
        for path, digest in manifest[key].items():
            require(sha256(path) == digest, 'Pinned file changed: ' + path)
    executable = Path(manifest['mapping_executable']).resolve()
    library = Path(manifest['mapping_library']).resolve()
    require(set(manifest['dynamic_binaries_sha256']) == {str(executable), str(library)},
            'Expected the selected occupied-only executable and weighted library')
    devel = library.parent.parent
    env = os.environ.copy()
    env.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    status_path = root / 'run_status.json'
    require(not status_path.exists(), 'Refusing to rerun an existing batch')
    status = {'state': 'running', 'started_utc': now(), 'jobs': 1,
              'stage': 'mapping', 'active': [], 'completed': [], 'retry_performed': False}

    def save():
        temporary = root / 'run_status.tmp'
        temporary.write_text(json.dumps(status, indent=2) + '\n')
        temporary.replace(status_path)

    def step(stage, command):
        status.update(stage=stage, active=[])
        save()
        print('Starting ' + stage, flush=True)
        with (root / (stage + '.log')).open('x') as log:
            subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)

    save()
    try:
        for index, variant in enumerate(variants, start=1):
            directory = Path(variant['directory'])
            status.update(stage='mapping', active=[variant['name']])
            save()
            print('[{}/{}] Starting {}'.format(index, len(variants), variant['name']), flush=True)
            started = time.monotonic()
            subprocess.run(['bash', str(HERE / 'run_score3_weighted.sh'),
                            str(Path(manifest['input_bag']).parent), str(directory),
                            str(variant['score_threshold']), str(variant['range_m']), '11343',
                            str(executable), str(library), str(manifest['stale_depth_margin_m']),
                            str(devel)], env=env, check=True)
            # run_weighted.sh has stopped its mapper and master before export starts.
            status['stage'] = 'export'
            save()
            with (directory / 'export.log').open('x') as log:
                subprocess.run([sys.executable, str(LEGACY / 'export_snapshot.py'),
                                str(directory / 'dynamic_final.bag'), str(directory / 'dynamic_final'),
                                '--title', 'Weighted Dynamic D-Map | range={}m margin={}m threshold={}'.format(
                                    variant['range_m'], manifest['stale_depth_margin_m'],
                                    variant['score_threshold'])], env=env, stdout=log,
                               stderr=subprocess.STDOUT, check=True)
            metadata = json.loads((directory / 'dynamic_final.json').read_text())
            status['completed'].append({'name': variant['name'],
                                        'score_threshold': variant['score_threshold'],
                                        'final_voxels': metadata['point_count'],
                                        'wall_seconds': time.monotonic() - started})
            status['active'] = []
            save()
            print('[{}/{}] Completed {}: {:,} occupied voxels'.format(
                index, len(variants), variant['name'], metadata['point_count']), flush=True)

        step('export_validation', [sys.executable, str(HERE / 'validate_exports.py'), str(root)])
        step('evaluation', [sys.executable, str(HERE / 'evaluate_single_25_full_gt.py'), str(root),
                            '--output', str(root / 'evaluation')])
        step('independent_audit', [sys.executable, str(HERE / 'audit_single_25_full_gt.py'), str(root),
                                   '--evaluation', str(root / 'evaluation')])
        status.update(state='complete', stage='complete', finished_utc=now())
        save()
        print('All weighted maps and full-GT evaluations completed.', flush=True)
    except BaseException as error:
        status.update(state='failed', error=repr(error), stopped_utc=now())
        save()
        raise


if __name__ == '__main__':
    main()
