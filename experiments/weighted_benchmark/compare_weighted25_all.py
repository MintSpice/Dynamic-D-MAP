#!/usr/bin/env python3
"""Compare four full-GT weighted 2.5 maps with the old count-2 / 0.20 m maps."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


METRICS = ('SA', 'DA', 'AA', 'HA')
DATASETS = ('KITTI00', 'KITTI05', 'AV2', 'Semindoor')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(4 << 20), b''):
            result.update(block)
    return result.hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text())


def one_result(path, algorithm, dataset):
    root = Path(path).resolve()
    metric_path = root / 'evaluation/metrics.json'
    audit_path = root / 'evaluation/independent_validation.json'
    manifest_path = root / 'experiment_manifest.json'
    mapping_path = root / 'mapping_validation.json'
    report, audit, manifest, mapping = map(read_json,
                                           (metric_path, audit_path, manifest_path, mapping_path))
    require(report['status'] == 'complete' and audit['status'] == 'passed'
            and mapping['status'] == 'passed', dataset + ': an evaluation is incomplete')
    require(len(report['results']) == len(audit['results']) == mapping['verified_variants'] > 0,
            dataset + ': inconsistent variant counts')
    require(manifest['dataset'] == dataset and manifest['gt_used_for_mapping'] is False,
            dataset + ': dataset or GT usage differs')
    require(manifest['stale_check_ranges_m'] == [20]
            and manifest['stale_depth_margin_m'] == 0.2
            and manifest['map_resolution_m'] == 0.1
            and manifest['occupied_insertion_range_m'] == 50.0,
            dataset + ': mapping configuration differs')
    require(manifest['gt_sha256'] == report['source']['gt_sha256']
            and manifest['input_bag_sha256'] == report['source']['canonical_bag_sha256'],
            dataset + ': input or GT hash differs')
    require(report['protocol']['method_specific_roi'] is False,
            dataset + ': evaluation applied a method-specific ROI')
    require(audit['all_integer_confusions_exact'] is True,
            dataset + ': independent pointwise check failed')
    selected = [row for row in report['results']
                if (row.get('score_threshold') == 2.5 if algorithm == 'weighted'
                    else row.get('miss_count') == 2)]
    require(len(selected) == 1, dataset + ': expected one matching result')
    result = selected[0]
    require(sum(row['method'] == result['method'] for row in audit['results']) == 1,
            dataset + ': independent audit did not cover the selected result')
    require(result['scope'] == 'full_provided_gt' and result['primary_scope'] is True,
            dataset + ': result did not use the full GT')
    require(result['removal_check_range_m'] == 20.0 and result['margin_m'] == 0.2,
            dataset + ': scored parameters differ')
    if algorithm == 'weighted':
        require(manifest['algorithm'] == 'ray_length_weighted_free_evidence'
                and 2.5 in manifest['score_thresholds']
                and result['score_threshold'] == 2.5,
                dataset + ': expected weighted score threshold 2.5')
    else:
        require(manifest['counts'] == [2] and result['miss_count'] == 2,
                dataset + ': expected old integer miss count 2')
    values = {metric: float(result[metric + '_percent']) for metric in METRICS}
    for metric in METRICS:
        require(math.isfinite(values[metric]) and 0 <= values[metric] <= 100,
                dataset + ': invalid ' + metric)
    sa, da = values['SA'], values['DA']
    require(math.isclose(values['AA'], math.sqrt(sa * da), abs_tol=1e-10)
            and math.isclose(values['HA'], 2 * sa * da / (sa + da) if sa + da else 0,
                             abs_tol=1e-10), dataset + ': score formulas changed')
    provenance = {'experiment': str(root), 'experiment_manifest_sha256': digest(manifest_path),
                  'metrics_json_sha256': digest(metric_path), 'independent_validation_sha256': digest(audit_path),
                  'mapping_validation_sha256': digest(mapping_path),
                  'canonical_bag_sha256': manifest['input_bag_sha256'],
                  'gt_sha256': manifest['gt_sha256'],
                  'static_total': result['static_total'], 'dynamic_total': result['dynamic_total'],
                  'final_map_voxels': result['final_map_voxels']}
    return values, provenance


def write_csv(path, fieldnames, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    args = parser.parse_args()
    root = args.experiment.resolve()
    config = read_json(root / 'experiment_manifest.json')
    require(config['algorithm'] == 'ray_length_weighted_free_evidence'
            and config['score_threshold'] == 2.5 and config['comparison_count'] == 2
            and config['removal_check_range_m'] == 20.0
            and config['depth_margin_m'] == 0.2,
            'Comparison settings differ from the requested experiment')
    require(tuple(config['datasets']) == DATASETS, 'Expected the same four datasets')
    output = root / 'comparison'
    require(not output.exists(), 'Refusing to overwrite an existing comparison')
    per_dataset, old_values, new_values, sources = [], [], [], {}
    for name in DATASETS:
        paths = config['datasets'][name]
        old, old_source = one_result(paths['count2_experiment'], 'count2', name)
        new, new_source = one_result(paths['weighted25_experiment'], 'weighted', name)
        for field in ('canonical_bag_sha256', 'gt_sha256', 'static_total', 'dynamic_total'):
            require(old_source[field] == new_source[field], name + ': comparison input differs: ' + field)
        row = {'dataset': name}
        for metric in METRICS:
            row.update({'count2_' + metric: old[metric],
                        'weighted25_' + metric: new[metric],
                        'delta_' + metric: new[metric] - old[metric]})
        per_dataset.append(row)
        old_values.append(old)
        new_values.append(new)
        sources[name] = {'count2': old_source, 'weighted25': new_source}
    means = []
    for method, values in [('count2', old_values), ('weighted25', new_values)]:
        means.append({'method': method, 'datasets': len(DATASETS),
                      **{metric: sum(row[metric] for row in values) / len(DATASETS)
                         for metric in METRICS}})
    differences = {metric: means[1][metric] - means[0][metric] for metric in METRICS}
    report = {
        'status': 'complete', 'scope': 'full_provided_gt',
        'protocol': 'Native occupied voxel membership; every original GT point contributes, '
                    'including duplicates and mixed-label voxels; no ROI',
        'dataset_mean': 'Arithmetic mean of four per-dataset percentages, equal dataset weights',
        'settings': {'removal_check_range_m': 20.0, 'depth_margin_m': 0.2,
                     'count2_miss_threshold': 2, 'weighted_score_threshold': 2.5},
        'per_dataset': per_dataset, 'equal_dataset_means': means,
        'weighted_minus_count2_percentage_points': differences,
        'sources': sources, 'script_sha256': digest(Path(__file__)),
        'experiment_manifest_sha256': digest(root / 'experiment_manifest.json'),
    }
    output.mkdir()
    write_csv(output / 'by_dataset.csv', ['dataset'] +
              [f'{prefix}_{metric}' for metric in METRICS
               for prefix in ('count2', 'weighted25', 'delta')], per_dataset)
    write_csv(output / 'equal_dataset_means.csv', ['method', 'datasets', *METRICS], means)
    with (output / 'summary.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print('Four-dataset full-GT comparison completed.', flush=True)
    for row in means:
        print('{}: {}'.format(row['method'], ' '.join('{}={:.4f}%'.format(metric, row[metric])
                                              for metric in METRICS)), flush=True)
    print('weighted25-count2: ' + ' '.join('{}={:+.4f}pp'.format(metric, differences[metric])
                                          for metric in METRICS), flush=True)


if __name__ == '__main__':
    main()
