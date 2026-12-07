#!/usr/bin/env python3
"""Run manifest variants sequentially on an isolated ROS master and export native maps."""
import argparse
import datetime
import json
import math
import subprocess
import sys
import time
from pathlib import Path

from evaluate_native_roi import sha256


def depth_margin(value):
    """Validate the manifest value and retain sufficient precision in its label."""
    if type(value) not in (int, float):
        raise ValueError('Depth margin must be a finite positive number of meters')
    try:
        margin = float(value)
    except OverflowError:
        raise ValueError('Depth margin must be a finite positive number of meters') from None
    if not math.isfinite(margin) or margin <= 0:
        raise ValueError('Depth margin must be a finite positive number of meters')
    label = str(margin)
    if 'e' not in label:
        whole, _, fraction = label.partition('.')
        label = whole + '.' + fraction.ljust(2, '0')
    return margin, label


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sweep', type=Path)
    parser.add_argument('--jobs', type=int, choices=(1,), default=1,
                        help='Exactly one mapper at a time; parallel mapping is disabled')
    args = parser.parse_args()
    root = args.sweep.resolve()
    experiment = json.loads((root / 'experiment_manifest.json').read_text())
    margin, margin_label = depth_margin(experiment.get('stale_depth_margin_m', 0.10))
    default_executable = Path(__file__).resolve().parents[2] / 'dmap_dynamic_ws/devel/lib/dmap/example'
    executable = Path(experiment.get('mapping_executable', default_executable)).resolve()
    if str(executable) not in experiment['dynamic_binaries_sha256']:
        raise ValueError('Selected mapper executable is missing from pinned binary hashes')
    ranges, counts = experiment['stale_check_ranges_m'], experiment['counts']
    if (not ranges or not counts or len(set(ranges)) != len(ranges) or len(set(counts)) != len(counts)
            or not set(ranges) <= {10, 15, 20, 30, 40, 50} or not set(counts) <= {1, 2, 3}):
        raise ValueError('Unsupported or duplicate ranges/counts in the manifest')
    expected = {(r, c) for r in ranges for c in counts}
    if 'requested_range_count_pairs' in experiment:
        pairs = experiment['requested_range_count_pairs']
        if (not isinstance(pairs, list) or not pairs
                or any(not isinstance(pair, list) or len(pair) != 2
                       or type(pair[0]) not in (int, float) or type(pair[1]) is not int
                       for pair in pairs)):
            raise ValueError('Requested range/count pairs must be a nonempty list of numeric pairs')
        requested = {tuple(pair) for pair in pairs}
        if (len(requested) != len(pairs) or not requested <= expected
                or {r for r, _ in requested} != set(ranges)
                or {c for _, c in requested} != set(counts)):
            raise ValueError('Requested pairs must be unique and match the declared ranges/counts')
        expected = requested
    variants = experiment['variants']
    if len(variants) != len(expected) or {(v['range_m'], v['count']) for v in variants} != expected:
        raise ValueError('Variants do not match the requested range/count combinations')
    total = len(variants)
    if sha256(experiment['input_bag']) != experiment['input_bag_sha256']:
        raise ValueError('Input bag hash changed')
    for path, expected_hash in experiment['dynamic_binaries_sha256'].items():
        if sha256(path) != expected_hash:
            raise ValueError('Dynamic binary changed: {}'.format(path))
    for variant in variants:
        directory = Path(variant['directory']).resolve()
        if directory.parent != root or directory.exists():
            raise ValueError('Output must be a new variant directory within the sweep: {}'.format(directory))
    status_path = root / 'run_status.json'
    if status_path.exists():
        raise FileExistsError(status_path)
    script_dir = Path(__file__).resolve().parent
    input_dir = Path(experiment['input_bag']).parent
    status = {'state': 'running', 'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
              'jobs': 1, 'stale_depth_margin_m': margin, 'completed': [], 'active': []}

    def save_status():
        status_path.write_text(json.dumps(status, indent=2) + '\n')

    def run_variant(variant, port):
        directory = Path(variant['directory'])
        started = time.monotonic()
        subprocess.run(['bash', str(script_dir / 'run_dynamic.sh'), str(input_dir), str(directory),
                        str(variant['count']), str(int(variant['range_m'])), str(port),
                        str(executable), margin_label], check=True)
        title = 'Dynamic D-Map | range={}m, margin={}m, count={}'.format(
            int(variant['range_m']), margin_label, variant['count'])
        with (directory / 'export.log').open('w') as output:
            subprocess.run([sys.executable, str(script_dir / 'export_snapshot.py'),
                            str(directory / 'dynamic_final.bag'), str(directory / 'dynamic_final'),
                            '--title', title], stdout=output, stderr=subprocess.STDOUT, check=True)
        metadata = json.loads((directory / 'dynamic_final.json').read_text())
        return {'name': variant['name'], 'wall_seconds': time.monotonic() - started,
                'ros_master_port': port, 'stale_depth_margin_m': margin,
                'final_voxels': metadata['point_count']}

    try:
        # A run must finish its mapper and export before the next variant starts.
        # Each child owns its params, master, mapper and logs on the same port.
        for index, variant in enumerate(variants, start=1):
            status['active'] = [variant['name']]
            save_status()
            print('[{}/{}] Starting {} on port 11343 (margin={}m)'.format(
                index, total, variant['name'], margin_label), flush=True)
            completed = run_variant(variant, 11343)
            status['completed'].append(completed)
            status['active'] = []
            save_status()
            print('[{}/{}] Completed {}: {:,} final voxels'.format(
                len(status['completed']), total, completed['name'], completed['final_voxels']), flush=True)
    except BaseException as error:
        status['state'] = 'failed'
        status['error'] = repr(error)
        save_status()
        raise
    status['state'] = 'complete'
    status['finished_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
    save_status()
    print('All {} mapping runs and native PCD exports completed.'.format(total), flush=True)


if __name__ == '__main__':
    main()
