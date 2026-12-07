#!/usr/bin/env python3
"""Plot full-GT accuracy against removal-check range from completed metrics."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evaluation', type=Path)
    parser.add_argument('--dataset-label', help='Display label; defaults to KITTI plus sequence name')
    args = parser.parse_args()
    report = json.loads((args.evaluation / 'metrics.json').read_text())
    rows = [r for r in report['results'] if r['primary_scope'] and r['role'] != 'baseline']
    if not rows:
        raise ValueError('No full-GT variant results to plot')
    counts = sorted({r['miss_count'] for r in rows})
    ranges = sorted({r['removal_check_range_m'] for r in rows})
    colors = ['#2563eb', '#d97706', '#059669', '#9333ea']
    outputs = [args.evaluation / ('accuracy_by_range.' + suffix) for suffix in ('png', 'pdf')]
    if any(p.exists() for p in outputs):
        raise FileExistsError('Plot output already exists')
    panels = [('SA_percent', 'SA: static preservation'), ('DA_percent', 'DA: dynamic removal'),
              ('AA_percent', 'AA: geometric mean'), ('HA_percent', 'HA: harmonic mean')]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True, constrained_layout=True)
    for axis, (field, title) in zip(axes.flat, panels):
        for index, count in enumerate(counts):
            color = colors[index % len(colors)]
            series = sorted([r for r in rows if r['miss_count'] == count],
                            key=lambda r: r['removal_check_range_m'])
            x = [r['removal_check_range_m'] for r in series]
            y = [r[field] for r in series]
            axis.plot(x, y, color=color, linewidth=1.8, label='Count {}'.format(count))
            for row in series:
                axis.plot(row['removal_check_range_m'], row[field], marker='o', color=color,
                          markerfacecolor='white' if row['role'] == 'reference' else color,
                          markersize=6)
        axis.set_title(title)
        axis.set_ylabel('Score [%]')
        axis.set_xticks(ranges)
        axis.grid(alpha=0.25)
        axis.legend(loc='best')
    for axis in axes[-1]:
        axis.set_xlabel('Dynamic removal-check range [m]')
    total = report['coverage']['full_provided_gt']['gt_points']
    sequence = Path(report['source']['gt_pcd']).parent.name
    margins = {r['margin_m'] for r in rows}
    insertion_ranges = {r['insertion_range_m'] for r in rows}
    if len(margins) != 1 or len(insertion_ranges) != 1:
        raise ValueError('This plot requires a common margin and insertion range')
    subtitle = ('Filled markers: new runs; open markers: existing maps re-evaluated on full GT'
                if any(r['role'] == 'reference' for r in rows)
                else 'All settings evaluated against the same complete GT point set')
    dataset_label = args.dataset_label or 'KITTI {}'.format(sequence)
    fig.suptitle('{} | {:,} GT points | margin {:.2f} m | insertion range {:g} m\n{}'.format(
        dataset_label, total, next(iter(margins)), next(iter(insertion_ranges)), subtitle), fontsize=12)
    fig.savefig(outputs[0], dpi=180)
    fig.savefig(outputs[1])
    plt.close(fig)
    print('\n'.join(str(p) for p in outputs))


if __name__ == '__main__':
    main()
