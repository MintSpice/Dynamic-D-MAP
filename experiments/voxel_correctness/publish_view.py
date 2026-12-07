#!/usr/bin/env python3
"""Publish prepared native voxel categories once on separately latched topics."""
import argparse
import gc
import json
from pathlib import Path

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    manifest = json.loads((args.directory / 'manifest.json').read_text())
    assert manifest['status'] == 'complete'
    rospy.init_node('av2_voxel_correctness_publisher')
    # Register the fixed frame even though all clouds already use world XYZ.
    fixed_frame = TransformStamped()
    fixed_frame.header.frame_id = 'voxel_view_origin'
    fixed_frame.child_frame_id = 'world'
    fixed_frame.transform.rotation.w = 1.0
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(fixed_frame)
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(('x', 'y', 'z'))]
    publishers = []
    for item in manifest['categories']:
        points = np.load(item['file'], mmap_mode='r', allow_pickle=False)
        assert points.dtype == np.dtype('<f4') and points.shape == (item['voxel_count'], 3)
        publisher = rospy.Publisher(item['topic'], PointCloud2, queue_size=1, latch=True)
        cloud = PointCloud2(header=Header(stamp=rospy.Time(0), frame_id='world'),
                            height=1, width=len(points), fields=fields,
                            is_bigendian=False, point_step=12, row_step=12 * len(points),
                            data=points.tobytes(), is_dense=True)
        publisher.publish(cloud)
        publishers.append(publisher)
        print('Published {}: {:,} voxels'.format(item['name'], len(points)), flush=True)
        del points, cloud
        gc.collect()
    (args.directory / 'publisher_ready.json').write_text(json.dumps({
        'status': 'ready', 'topics': [c['topic'] for c in manifest['categories']],
        'total_voxels': sum(c['voxel_count'] for c in manifest['categories']),
        'downsampling': False}) + '\n')
    rospy.spin()


if __name__ == '__main__':
    main()
