#!/usr/bin/env python3
"""Prepare three new weighted-2.5 datasets and a four-dataset comparison."""
import hashlib
import json
from pathlib import Path

from compare_weighted25_all import one_result


REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
ROOT = REPO / 'runs/weighted25_cross_dataset_20261202_001'
OLD_ROOT = REPO / 'runs/margin_sweep_range20_count2_20261122_001'
AV2_ROOT = REPO / 'runs/av2_weighted_range20_margin020_thresholds_20261126_001'
NEW = {'KITTI00': 'kitti00', 'KITTI05': 'kitti05', 'Semindoor': 'semindoor'}
OLD = {'KITTI00': 'kitti00_margin020', 'KITTI05': 'kitti05_margin020',
       'AV2': 'av2_margin020', 'Semindoor': 'semindoor_margin020'}


def digest(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(4 << 20), b''):
            value.update(block)
    return value.hexdigest()


def write_new(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2)
        stream.write('\n')


def main():
    if ROOT.exists():
        raise FileExistsError('Refusing to replace an existing experiment: ' + str(ROOT))
    av2_manifest = json.loads((AV2_ROOT / 'experiment_manifest.json').read_text())
    one_result(AV2_ROOT, 'weighted', 'AV2')
    shared_files = (
        'mapping_executable', 'mapping_library', 'dynamic_binaries_sha256',
        'weighted_validation', 'weighted_validation_sha256',
        'snapshot_build_provenance', 'snapshot_build_provenance_sha256',
    )
    new_runner_names = (
        'run_single_25_batch.py', 'run_score3_weighted.sh', 'validate_exports.py',
        'evaluate_single_25_full_gt.py', 'audit_single_25_full_gt.py',
    )
    helper_paths = (
        REPO / 'experiments/kitti_benchmark/export_snapshot.py',
        REPO / 'experiments/kitti_benchmark/stop_on_oom.py',
        REPO / 'experiments/final_maps/feed_and_snapshot.py',
    )
    runner_paths = tuple(HERE / name for name in new_runner_names) + helper_paths
    runner_hashes = {str(path): digest(path) for path in runner_paths}
    for path, expected in av2_manifest['dynamic_binaries_sha256'].items():
        if digest(path) != expected:
            raise ValueError('Weighted binary has changed: ' + path)
    for field in ('weighted_validation', 'snapshot_build_provenance'):
        if digest(av2_manifest[field]) != av2_manifest[field + '_sha256']:
            raise ValueError('Weighted provenance has changed: ' + field)

    datasets = {}
    child_manifests = {}
    one_result(OLD_ROOT / OLD['AV2'], 'count2', 'AV2')
    for dataset, slug in NEW.items():
        count_root = OLD_ROOT / OLD[dataset]
        one_result(count_root, 'count2', dataset)
        old = json.loads((count_root / 'experiment_manifest.json').read_text())
        child_root = ROOT / slug
        manifest = {
            'dataset': dataset,
            'algorithm': 'ray_length_weighted_free_evidence',
            **{field: old[field] for field in (
                'input_bag', 'input_bag_sha256', 'baseline_params',
                'baseline_params_sha256', 'input_manifest', 'input_manifest_sha256',
                'scan_count', 'timestamp_policy', 'gt_pcd', 'gt_sha256',
            )},
            'score_thresholds': [2.5],
            'stale_check_ranges_m': [20.0],
            'stale_depth_margin_m': 0.2,
            'stale_reset_seconds': 5.0,
            'map_resolution_m': 0.1,
            'occupied_insertion_range_m': 50.0,
            'gt_used_for_mapping': False,
            'varied_parameters': ['stale_score_threshold'],
            'primary_evaluation': 'Every provided GT point, native occupied voxel membership; no ROI',
            'execution': {
                'jobs': 1,
                'ros_master_ports': [11343],
                'oom_policy': 'Immediately stop entire batch on any new kernel OOM; no retry or later dataset',
            },
            **{field: av2_manifest[field] for field in shared_files},
            'runner_sha256': runner_hashes,
            'variants': [{
                'name': 'range_20_score_2p5',
                'range_m': 20.0,
                'score_threshold': 2.5,
                'directory': str(child_root / 'range_20_score_2p5'),
            }],
            'count2_reference': str(count_root),
        }
        child_manifests[dataset] = manifest
        datasets[dataset] = {
            'weighted25_experiment': str(child_root),
            'count2_experiment': str(count_root),
        }
    datasets['AV2'] = {
        'weighted25_experiment': str(AV2_ROOT),
        'count2_experiment': str(OLD_ROOT / OLD['AV2']),
    }
    # Preserve the same order in the summary and in the source manifest.
    datasets = {name: datasets[name] for name in ('KITTI00', 'KITTI05', 'AV2', 'Semindoor')}
    ROOT.mkdir()
    for dataset, slug in NEW.items():
        child_root = ROOT / slug
        child_root.mkdir()
        path = child_root / 'experiment_manifest.json'
        write_new(path, child_manifests[dataset])
        datasets[dataset]['weighted_manifest_sha256'] = digest(path)
    cross_runner_paths = (
        HERE / 'run_weighted25_all.py', HERE / 'launch_weighted25_all.sh',
        HERE / 'compare_weighted25_all.py', HERE / 'prepare_weighted25_all.py',
        REPO / 'experiments/kitti_benchmark/stop_on_oom.py',
    )
    cross_manifest = {
        'algorithm': 'ray_length_weighted_free_evidence',
        'score_threshold': 2.5,
        'comparison_count': 2,
        'removal_check_range_m': 20.0,
        'depth_margin_m': 0.2,
        'new_datasets': ['KITTI00', 'KITTI05', 'Semindoor'],
        'execution': {'jobs': 1, 'oom_policy': 'Stop all experiment processes immediately on new kernel OOM; no retry'},
        'datasets': datasets,
        'runner_sha256': {str(path): digest(path) for path in cross_runner_paths},
        'comparison_scope': 'All provided GT points, native occupied voxel membership; no ROI',
        'dataset_mean': 'Arithmetic mean of four per-dataset percentages, equal dataset weights',
    }
    write_new(ROOT / 'experiment_manifest.json', cross_manifest)
    print(ROOT)


if __name__ == '__main__':
    main()
