#!/usr/bin/env python3
"""Publish final occupied maps and baseline-minus-improved maps as latched ROS topics."""
import argparse
import os

import rosbag
import rospy
from sensor_msgs.msg import PointCloud2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag_name', choices=['Dynamic01', 'Dynamic03'])
    args = parser.parse_args()
    rospy.init_node('dmap_saved_maps')
    repo_root = os.path.realpath(os.path.join(os.path.dirname(__file__), '../..'))
    output_dir = os.path.join(os.environ.get('DMAP_RESULTS_ROOT',
                                            os.path.join(repo_root, 'reference_results')),
                              args.bag_name)
    publishers = []
    items = [('baseline_final.bag', '/final/baseline', '/dmap_gridmap')]
    for variant in ('005', '010', '020'):
        items.append(('{}_final.bag'.format(variant), '/final/margin_{}'.format(variant), '/dmap_gridmap'))
        items.append(('{}_baseline_minus_improved.bag'.format(variant),
                      '/final/baseline_minus_{}'.format(variant), '/difference/dmap_gridmap'))
    for filename, topic, source_topic in items:
        with rosbag.Bag(os.path.join(output_dir, filename)) as bag:
            records = list(bag.read_messages(topics=[source_topic]))
        if len(records) != 1:
            raise RuntimeError('Expected one map in {}'.format(filename))
        msg = records[0].message
        publisher = rospy.Publisher(topic, PointCloud2, latch=True, queue_size=1)
        publishers.append((publisher, msg))
    rospy.sleep(1)
    for publisher, msg in publishers:
        publisher.publish(msg)
        print('{}: {} voxels'.format(publisher.name, msg.width * msg.height), flush=True)
    rospy.spin()


if __name__ == '__main__':
    main()
