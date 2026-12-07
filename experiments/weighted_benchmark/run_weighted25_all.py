#!/usr/bin/env python3
"""Map KITTI00, KITTI05, and Semindoor sequentially, then compare four datasets."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


HERE = Path(__file__).resolve().parent


def digest(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(4 << 20), b''):
            result.update(block)
    return result.hexdigest()


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    args = parser.parse_args()
    root = args.experiment.resolve()
    manifest_path = root / 'experiment_manifest.json'
    manifest = json.loads(manifest_path.read_text())
    if (manifest['algorithm'] != 'ray_length_weighted_free_evidence'
            or manifest['score_threshold'] != 2.5 or manifest['comparison_count'] != 2
            or manifest['removal_check_range_m'] != 20.0
            or manifest['depth_margin_m'] != 0.2
            or manifest['execution']['jobs'] != 1
            or manifest['new_datasets'] != ['KITTI00', 'KITTI05', 'Semindoor']):
        raise ValueError('Unexpected comparison settings or nonsequential execution')
    if (root / 'run_status.json').exists():
        raise FileExistsError('Refusing to rerun an existing cross-dataset batch')
    for path, expected in manifest['runner_sha256'].items():
        if digest(path) != expected:
            raise ValueError('Pinned script changed: ' + path)
    for name in manifest['new_datasets']:
        subroot = Path(manifest['datasets'][name]['weighted25_experiment']).resolve()
        if subroot.parent != root or not (subroot / 'experiment_manifest.json').is_file():
            raise ValueError('Missing prepared experiment for ' + name)
        if digest(subroot / 'experiment_manifest.json') != manifest['datasets'][name]['weighted_manifest_sha256']:
            raise ValueError('Weighted manifest changed for ' + name)
        if (subroot / 'run_status.json').exists() or (subroot / 'range_20_score_2p5').exists():
            raise FileExistsError('Experiment already started: ' + name)
    env = os.environ.copy()
    env.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    status_path = root / 'run_status.json'
    status = {'state': 'running', 'started_utc': now(), 'jobs': 1,
              'active': None, 'completed': [], 'retry_performed': False}

    def save():
        temporary = root / 'run_status.tmp'
        temporary.write_text(json.dumps(status, indent=2) + '\n')
        temporary.replace(status_path)

    save()
    try:
        for name in manifest['new_datasets']:
            subroot = Path(manifest['datasets'][name]['weighted25_experiment'])
            status['active'] = name
            save()
            print('Starting ' + name + ': weighted threshold 2.5, 20 m, margin 0.20 m', flush=True)
            with (subroot / 'batch.log').open('x') as log:
                subprocess.run([sys.executable, str(HERE / 'run_single_25_batch.py'), str(subroot)],
                               env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
            child_status = json.loads((subroot / 'run_status.json').read_text())
            if (child_status['state'] != 'complete'
                    or json.loads((subroot / 'mapping_validation.json').read_text())['status'] != 'passed'
                    or json.loads((subroot / 'evaluation/independent_validation.json').read_text())['status'] != 'passed'):
                raise ValueError('Mapping or evaluation did not validate for ' + name)
            status['completed'].append(name)
            status['active'] = None
            save()
            print('Completed and independently validated ' + name, flush=True)
        status['active'] = 'comparison'
        save()
        with (root / 'comparison.log').open('x') as log:
            subprocess.run([sys.executable, str(HERE / 'compare_weighted25_all.py'), str(root)],
                           env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
        status.update(state='complete', active=None, finished_utc=now())
        save()
        print('Weighted 2.5 maps and four-dataset comparison completed.', flush=True)
    except BaseException as error:
        status.update(state='failed', error=repr(error), stopped_utc=now())
        save()
        raise


if __name__ == '__main__':
    main()
