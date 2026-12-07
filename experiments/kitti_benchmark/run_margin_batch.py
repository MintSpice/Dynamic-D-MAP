#!/usr/bin/env python3
"""Run and independently evaluate an explicit margin batch, strictly sequentially."""
import argparse
import csv
import datetime
import json
from pathlib import Path
import subprocess
import sys
import time

from evaluate_native_roi import sha256


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def read_rows(path):
    with Path(path).open(newline='') as stream:
        return list(csv.DictReader(stream))


def write_rows(path, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    args = parser.parse_args()
    root = args.batch.resolve()
    batch = read_json(root / 'batch_manifest.json')
    cases = batch['experiments']
    assert len(cases) == 8 and batch['jobs'] == 1
    assert len({(c['dataset'], c['margin_m']) for c in cases}) == 8
    assert set(c['margin_m'] for c in cases) == {0.05, 0.20}
    assert len({c['dataset'] for c in cases}) == 4
    script_dir = Path(__file__).resolve().parent
    status_path = root / 'batch_status.json'
    if status_path.exists():
        raise FileExistsError(status_path)
    status = {'state': 'running', 'started_utc': now(), 'jobs': 1,
              'completed': [], 'active': None, 'stage': 'preflight'}
    write_json(status_path, status)
    results = []
    try:
        for number, case in enumerate(cases, 1):
            for path, digest in batch['scripts_sha256'].items():
                assert sha256(path) == digest, 'Script changed: ' + path
            directory = Path(case['directory'])
            assert directory.parent == root
            experiment_path = directory / 'experiment_manifest.json'
            assert sha256(experiment_path) == case['experiment_manifest_sha256']
            experiment = read_json(experiment_path)
            assert experiment['stale_depth_margin_m'] == case['margin_m']
            assert experiment['counts'] == [2] and experiment['stale_check_ranges_m'] == [20]
            assert experiment['execution']['jobs'] == 1
            status['active'] = case['name']
            case_started = time.monotonic()
            stages = [
                ('mapping', [sys.executable, str(script_dir / 'run_range_sweep.py'),
                             str(directory), '--jobs', '1']),
                ('validate_export', [sys.executable, str(script_dir / 'validate_saved_exports.py'),
                                     str(directory)]),
                ('evaluate', [sys.executable, str(script_dir / 'evaluate_variants_full_gt.py'),
                              str(directory), '--output', str(directory / 'evaluation')]),
                ('independent_audit', [sys.executable, str(script_dir / 'audit_full_gt.py'),
                                       str(directory)]),
            ]
            for stage, command in stages:
                status['stage'] = stage
                write_json(status_path, status)
                print('[{}/8] {}: {}'.format(number, case['name'], stage), flush=True)
                with (directory / (stage + '.log')).open('x') as log:
                    subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
            assert read_json(directory / 'mapping_validation.json')['status'] == 'passed'
            audit = read_json(directory / 'evaluation/independent_validation.json')
            assert audit['status'] == 'passed'
            rows = read_rows(directory / 'evaluation/metrics.csv')
            assert len(rows) == 1 and rows[0]['scope'] == 'full_provided_gt'
            row = dict(dataset=case['dataset'], result_origin='new_margin_experiment',
                       experiment=str(directory), **rows[0])
            assert float(row['margin_m']) == case['margin_m']
            results.append(row)
            completed = {'name': case['name'], 'dataset': case['dataset'],
                         'margin_m': case['margin_m'], 'wall_seconds': time.monotonic() - case_started,
                         'metrics': {m: float(row[m + '_percent']) for m in ['SA', 'DA', 'AA', 'HA']}}
            status['completed'].append(completed)
            status['active'] = None
            status['stage'] = 'between_experiments'
            write_json(status_path, status)
            print('Completed {}: {}'.format(case['name'], completed['metrics']), flush=True)
        output = root / 'evaluation'
        output.mkdir()
        write_rows(output / 'metrics.csv', results)
        comparison = list(results)
        for reference in batch['references_margin010']:
            path = Path(reference['metrics_csv'])
            assert sha256(path) == reference['metrics_csv_sha256']
            selected = [r for r in read_rows(path)
                        if r['scope'] == 'full_provided_gt'
                        and r['removal_check_range_m'] and float(r['removal_check_range_m']) == 20
                        and r['miss_count'] and int(r['miss_count']) == 2
                        and r['margin_m'] and float(r['margin_m']) == .1]
            assert len(selected) == 1
            comparison.append(dict(dataset=reference['dataset'], result_origin='existing_margin010_reference',
                                   experiment=reference['experiment'], **selected[0]))
        comparison.sort(key=lambda r: (list(batch['datasets']).index(r['dataset']), float(r['margin_m'])))
        write_rows(output / 'comparison_with_margin010.csv', comparison)
        means = []
        for margin in (.05, .1, .2):
            rows = [r for r in comparison if float(r['margin_m']) == margin]
            assert len(rows) == 4 and len({r['dataset'] for r in rows}) == 4
            means.append(dict(margin_m=margin, range_m=20, count=2, datasets=4,
                              **{'mean_' + m + '_percent': sum(float(r[m + '_percent']) for r in rows) / 4
                                 for m in ['SA', 'DA', 'AA', 'HA']}))
        write_rows(output / 'mean_by_margin.csv', means)
        write_json(output / 'summary.json', {'status': 'complete', 'new_experiments': 8,
                   'jobs': 1, 'protocol': 'Full provided GT, native occupancy, each original point counted; equal weight per dataset for mean scores',
                   'results': results, 'references_and_results': comparison, 'equal_dataset_means': means})
        status.update(state='complete', stage='complete', finished_utc=now())
        write_json(status_path, status)
        print('All eight sequential experiments and independent evaluations completed.', flush=True)
    except BaseException as error:
        status.update(state='failed', error=repr(error), stopped_utc=now())
        write_json(status_path, status)
        raise


if __name__ == '__main__':
    main()
