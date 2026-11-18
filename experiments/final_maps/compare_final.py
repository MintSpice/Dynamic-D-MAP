#!/usr/bin/env python3
"""Compare saved D-Map occupied voxel centers on the common 0.10 m lattice."""
import argparse
import csv
import json
import os
import struct

import rosbag
import rospy
import yaml
from sensor_msgs import point_cloud2
from std_msgs.msg import Header


def read_map(path, origin, resolution):
    with rosbag.Bag(path) as bag:
        messages = list(bag.read_messages(topics=['/dmap_gridmap']))
    if len(messages) != 1:
        raise ValueError('{} has {} final maps; expected one'.format(path, len(messages)))
    msg = messages[0].message
    keys = set()
    for x, y, z in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
        keys.add(tuple(int(round((value - low - resolution / 2) / resolution))
                       for value, low in zip((x, y, z), origin)))
    if len(keys) != msg.width * msg.height:
        raise ValueError('{} has duplicated voxel keys'.format(path))
    return keys, msg.header.stamp, msg.header.frame_id


def coordinates(keys, origin, resolution):
    for key in sorted(keys):
        yield tuple(low + (index + 0.5) * resolution for low, index in zip(origin, key))


def save_cloud(path, topic, keys, origin, resolution, stamp, frame_id):
    header = Header(stamp=stamp, frame_id=frame_id)
    points = list(coordinates(keys, origin, resolution))
    cloud = point_cloud2.create_cloud_xyz32(header, points)
    with rosbag.Bag(path, 'w') as bag:
        bag.write(topic, cloud, stamp)


def save_pcd(path, keys, origin, resolution):
    with open(path, 'wb') as out:
        out.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
                   'COUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                   'POINTS {}\nDATA binary\n'.format(len(keys), len(keys))).encode())
        for point in coordinates(keys, origin, resolution):
            out.write(struct.pack('<fff', *point))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag_name', choices=['Dynamic01', 'Dynamic03'])
    args = parser.parse_args()
    here = os.path.dirname(os.path.realpath(__file__))
    repo_root = os.path.realpath(os.path.join(here, '../..'))
    output_dir = os.path.join(os.environ.get('DMAP_RESULTS_ROOT', os.path.join(repo_root, 'runs')), args.bag_name)
    config_path = os.path.join(repo_root, 'catkin_ws/src/D-Map/config',
                               '{}_mid360.yaml'.format(args.bag_name.lower()))
    with open(config_path) as source:
        config = yaml.safe_load(source)
    origin = config['environment'][:3]
    resolution = 0.1
    baseline, base_stamp, frame = read_map(os.path.join(output_dir, 'baseline_final.bag'), origin, resolution)
    save_pcd(os.path.join(output_dir, 'baseline_final.pcd'), baseline, origin, resolution)
    rows = []
    for variant, margin in [('005', 0.05), ('010', 0.10), ('020', 0.20)]:
        improved, stamp, improved_frame = read_map(
            os.path.join(output_dir, '{}_final.bag'.format(variant)), origin, resolution)
        if stamp != base_stamp or improved_frame != frame:
            raise ValueError('Final maps do not share scan stamp and frame: {}'.format(variant))
        removed = baseline - improved
        added = improved - baseline
        save_pcd(os.path.join(output_dir, '{}_final.pcd'.format(variant)), improved, origin, resolution)
        save_pcd(os.path.join(output_dir, '{}_baseline_minus_improved.pcd'.format(variant)), removed, origin, resolution)
        save_cloud(os.path.join(output_dir, '{}_baseline_minus_improved.bag'.format(variant)),
                   '/difference/dmap_gridmap', removed, origin, resolution, stamp, frame)
        row = {'bag': args.bag_name, 'margin_m': margin, 'baseline_voxels': len(baseline),
               'improved_voxels': len(improved), 'baseline_minus_improved_voxels': len(removed),
               'improved_minus_baseline_voxels': len(added),
               'net_voxel_difference': len(baseline) - len(improved),
               'final_scan_stamp_ns': stamp.to_nsec(), 'frame_id': frame}
        rows.append(row)
    with open(os.path.join(output_dir, 'final_comparison.json'), 'w') as out:
        json.dump(rows, out, indent=2)
    with open(os.path.join(output_dir, 'final_comparison.csv'), 'w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(rows, indent=2))


if __name__ == '__main__':
    main()
