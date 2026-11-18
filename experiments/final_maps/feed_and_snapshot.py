#!/usr/bin/env python3
"""Replay one canonical FAST-LIO scan at a time and save the final D-Map cloud."""
import argparse
import bisect
import json
import threading
import time

import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, Header


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input_bag')
    parser.add_argument('output_bag')
    parser.add_argument('--limit', type=int, default=0)
    args = parser.parse_args()
    rospy.init_node('dmap_experiment_feed', anonymous=True, disable_signals=True)
    condition = threading.Condition()
    state = {'processed': None, 'map': None}

    def on_processed(msg):
        with condition:
            state['processed'] = msg.stamp.to_nsec()
            condition.notify_all()

    def on_map(msg):
        with condition:
            state['map'] = msg
            condition.notify_all()

    rospy.Subscriber('/dmap_processed', Header, on_processed, queue_size=10)
    rospy.Subscriber('/dmap_gridmap', PointCloud2, on_map, queue_size=1,
                     buff_size=128 * 1024 * 1024)
    odom_pub = rospy.Publisher('/Odometry', Odometry, queue_size=1)
    cloud_pub = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
    snapshot_pub = rospy.Publisher('/dmap_snapshot_request', Empty, queue_size=1)

    with rosbag.Bag(args.input_bag) as bag:
        odoms = {msg.header.stamp.to_nsec(): msg
                 for _, msg, _ in bag.read_messages(topics=['/Odometry'])}
        stamps = sorted(odoms)
        if not stamps:
            raise RuntimeError('No odometry in canonical bag')
        deadline = time.monotonic() + 60
        while (odom_pub.get_num_connections() < 1 or cloud_pub.get_num_connections() < 1
               or snapshot_pub.get_num_connections() < 1):
            if time.monotonic() > deadline:
                raise TimeoutError('D-Map subscribers did not connect')
            time.sleep(0.1)
        time.sleep(0.3)
        processed = 0
        max_stamp_error_ns = 0
        last_stamp = None
        for _, cloud, _ in bag.read_messages(topics=['/cloud_registered']):
            cloud_stamp = cloud.header.stamp.to_nsec()
            index = bisect.bisect_left(stamps, cloud_stamp)
            candidates = stamps[max(0, index - 1):min(len(stamps), index + 1)]
            if not candidates:
                raise RuntimeError('No odometry for cloud')
            nearest = min(candidates, key=lambda stamp: abs(stamp - cloud_stamp))
            error_ns = abs(nearest - cloud_stamp)
            if error_ns > 10_000_000:
                raise RuntimeError('Cloud/odom stamp gap exceeds 10 ms: {}'.format(error_ns))
            max_stamp_error_ns = max(max_stamp_error_ns, error_ns)
            with condition:
                state['processed'] = None
            odom_pub.publish(odoms[nearest])
            cloud_pub.publish(cloud)
            deadline = time.monotonic() + 60
            with condition:
                while state['processed'] != cloud_stamp:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('No D-Map completion for scan {} stamp {}'.format(
                            processed + 1, cloud_stamp))
                    condition.wait(min(remaining, 0.5))
            processed += 1
            last_stamp = cloud_stamp
            if processed % 100 == 0:
                print('processed {} scans'.format(processed), flush=True)
            if args.limit and processed >= args.limit:
                break
        if processed == 0:
            raise RuntimeError('No clouds in canonical bag')

    for _ in range(3):
        snapshot_pub.publish(Empty())
        deadline = time.monotonic() + 30
        with condition:
            while state['map'] is None or state['map'].header.stamp.to_nsec() != last_stamp:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                condition.wait(min(remaining, 0.5))
            if state['map'] is not None and state['map'].header.stamp.to_nsec() == last_stamp:
                final_map = state['map']
                break
    else:
        raise TimeoutError('No final snapshot after {} processed scans'.format(processed))

    with rosbag.Bag(args.output_bag, 'w') as output:
        output.write('/dmap_gridmap', final_map, final_map.header.stamp)
    metrics = {'processed_scans': processed, 'last_scan_stamp_ns': last_stamp,
               'max_cloud_odom_gap_ms': max_stamp_error_ns / 1e6,
               'final_voxel_messages': final_map.width * final_map.height,
               'frame_id': final_map.header.frame_id}
    with open(args.output_bag + '.json', 'w') as out:
        json.dump(metrics, out, indent=2)
    print(json.dumps(metrics), flush=True)


if __name__ == '__main__':
    main()
