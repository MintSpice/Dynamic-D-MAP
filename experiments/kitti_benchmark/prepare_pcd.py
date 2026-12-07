#!/usr/bin/env python3
"""Adapt benchmark world-frame XYZI PCD scans to a paired ROS input bag."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy
import yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def read_pcd(path):
    with path.open('rb') as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('Missing DATA header: {}'.format(path))
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        expected = {'FIELDS': ['x', 'y', 'z', 'intensity'],
                    'SIZE': ['4'] * 4, 'TYPE': ['F'] * 4,
                    'COUNT': ['1'] * 4, 'DATA': ['binary']}
        for key, value in expected.items():
            if header.get(key) != value:
                raise ValueError('Unsupported {} in {}'.format(key, path))
        count = int(header['POINTS'][0])
        payload = stream.read()
    if len(payload) != count * 16:
        raise ValueError('PCD payload size mismatch: {}'.format(path))
    points = np.frombuffer(payload, dtype='<f4').reshape(count, 4).copy()
    pose = np.asarray(header['VIEWPOINT'], dtype=np.float64)
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError('Invalid VIEWPOINT: {}'.format(path))
    if not np.isfinite(points[:, :3]).all():
        raise ValueError('Non-finite input XYZ: {}'.format(path))
    norm = np.linalg.norm(pose[3:])
    if abs(norm - 1.0) > 1e-3:
        raise ValueError('Invalid pose quaternion norm: {}'.format(path))
    pose[3:] /= norm
    return points, pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--sensor-config', type=Path,
                        help='Sensor angular parameters; defaults to the existing Velodyne config')
    args = parser.parse_args()
    paths = sorted((args.dataset / 'pcd').glob('*.pcd'), key=lambda p: int(p.stem))
    if not paths:
        raise ValueError('No PCD scans found')
    args.output.mkdir(parents=True, exist_ok=True)
    output_bag = args.output / 'canonical.bag'
    if output_bag.exists():
        raise FileExistsError(output_bag)
    repo = Path(__file__).resolve().parents[2]
    sensor_config = (args.sensor_config or repo / 'catkin_ws/src/D-Map/config/velodyne.yaml').resolve()
    with sensor_config.open() as stream:
        config = yaml.safe_load(stream)
    first_index = int(paths[0].stem)
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    input_points, over_range = 0, 0
    source_intensity_values = set()
    frames = []
    fields = [PointField(name=name, offset=4 * i,
                         datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    with rosbag.Bag(str(output_bag), 'w') as bag:
        for seq, path in enumerate(paths):
            points, pose = read_pcd(path)
            lower = np.minimum(lower, np.minimum(points[:, :3].min(axis=0), pose[:3]))
            upper = np.maximum(upper, np.maximum(points[:, :3].max(axis=0), pose[:3]))
            source_intensity_values.update(float(v) for v in np.unique(points[:, 3]))
            # Source intensity may contain GT. Never forward it to the mapper.
            points[:, 3] = 0.0
            stamp_ns = 1_000_000_000 + (int(path.stem) - first_index) * 100_000_000
            stamp = rospy.Time(stamp_ns // 1_000_000_000, stamp_ns % 1_000_000_000)
            header = Header(seq=seq, stamp=stamp, frame_id='world')
            cloud = PointCloud2(header=header, height=1, width=len(points),
                                fields=fields, is_bigendian=False, point_step=16,
                                row_step=16 * len(points), data=points.tobytes(),
                                is_dense=True)
            odom = Odometry(header=header, child_frame_id='velodyne')
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = pose[:3]
            odom.pose.pose.orientation.w, odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z = pose[3:]
            bag.write('/Odometry', odom, stamp)
            bag.write('/cloud_registered', cloud, stamp)
            input_points += len(points)
            over_range += int(np.count_nonzero(np.linalg.norm(points[:, :3] - pose[:3], axis=1) > 50.0))
            frames.append({'file': path.name, 'points': len(points),
                           'stamp_ns': stamp_ns,
                           'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
            if (seq + 1) % 25 == 0 or seq + 1 == len(paths):
                print('prepared {}/{} scans'.format(seq + 1, len(paths)), flush=True)
    # Include all input XYZ with a margin, independent of GT labels.
    bounds = np.r_[np.floor(lower / 5) * 5 - 5, np.ceil(upper / 5) * 5 + 5].tolist()
    config.update({'environment': bounds, 'FOV_depth': 50.0,
                   'extrinsic_T': [0.0, 0.0, 0.0], 'extrinsic_q': [0.0, 0.0, 0.0, 1.0],
                   'point_frame': 'world', 'fixed_frame': 'world',
                   'lidar_topic': '/cloud_registered', 'odom_topic': '/Odometry',
                   'odom_topic_type': 'odometry', 'map_res_min': 0.1,
                   'map_res_init': 5.0, 'full_ratio': 0.9, 'depthmap_accuracy': 1.0,
                   'sliding_en': False, 'print_en': False, 'vis_en': False,
                   'log_map': False, 'sync_map_stamp_en': True,
                   'experiment_snapshot_en': True})
    with (args.output / 'baseline_params.yaml').open('w') as stream:
        yaml.safe_dump(config, stream, sort_keys=True)
    manifest = {'source_dataset': str(args.dataset.resolve()),
                'scan_count': len(paths), 'input_point_count': input_points,
                'first_frame': paths[0].stem, 'last_frame': paths[-1].stem,
                'timestamp_policy': 'synthetic 10 Hz using original frame-index gaps, start=1 s; not recovered sensor timestamps',
                'coordinates': 'input XYZ already world; supplied VIEWPOINT is the common reference pose; quaternion normalized',
                'intensity_policy': 'all mapper input intensities set to zero; source files unchanged',
                'source_intensity_values': sorted(source_intensity_values),
                'gt_usage': 'gt_cloud.pcd not read or supplied to mapper',
                'xyz_min': lower.tolist(), 'xyz_max': upper.tolist(),
                'points_beyond_50m_with_stored_pose': over_range,
                'sensor_config_source': str(sensor_config),
                'sensor_config_sha256': hashlib.sha256(sensor_config.read_bytes()).hexdigest(),
                'frames': frames}
    with (args.output / 'input_manifest.json').open('w') as stream:
        json.dump(manifest, stream, indent=2)
    print(json.dumps({key: value for key, value in manifest.items() if key != 'frames'}, indent=2))


if __name__ == '__main__':
    main()
