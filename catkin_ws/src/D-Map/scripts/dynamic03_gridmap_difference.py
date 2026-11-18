#!/usr/bin/env python3
"""Publish voxels present in the baseline D-Map but absent from the improved map.

The two map snapshots are paired by the LiDAR scan timestamp written by the
comparison launch. Unmatched snapshots are discarded instead of compared.
"""

from collections import OrderedDict
from threading import Lock

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def voxel_keys(cloud, origin, resolution):
    offsets = {field.name: field.offset for field in cloud.fields}
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets[axis] for axis in "xyz"],
            "itemsize": cloud.point_step,
        }
    )
    if cloud.height != 1 or cloud.row_step != cloud.width * cloud.point_step:
        raise ValueError("Expected an unorganized, contiguous D-Map point cloud")
    points = np.frombuffer(cloud.data, dtype=dtype, count=cloud.width)
    xyz = np.column_stack([points[axis] for axis in "xyz"])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    indices = np.floor((xyz - origin) / resolution).astype("<i4")
    return np.unique(np.ascontiguousarray(indices).view("V12").reshape(-1))


def point_cloud(stamp, frame_id, keys, origin, resolution):
    indices = keys.view("<i4").reshape(-1, 3)
    xyz = (indices.astype(np.float32) + 0.5) * resolution + origin.astype(np.float32)
    xyz = np.ascontiguousarray(xyz, dtype="<f4")
    fields = [
        PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, axis in enumerate("xyz")
    ]
    return PointCloud2(
        header=Header(stamp=stamp, frame_id=frame_id),
        height=1,
        width=len(xyz),
        fields=fields,
        is_bigendian=False,
        point_step=12,
        row_step=12 * len(xyz),
        data=xyz.tobytes(),
        is_dense=True,
    )


def main():
    rospy.init_node("dynamic03_gridmap_difference")
    resolution = float(rospy.get_param("~resolution", 0.2))
    origin = np.asarray(rospy.get_param("~environment_min", [-160, -160, -20]), dtype=np.float64)
    if resolution <= 0 or origin.shape != (3,):
        raise ValueError("Invalid comparison grid resolution or environment minimum")
    publisher = rospy.Publisher("/comparison/baseline_only", PointCloud2, queue_size=1, latch=True)
    pending = {"baseline": OrderedDict(), "improved": OrderedDict()}
    lock = Lock()
    matched = [0]

    def receive(side):
        other = "improved" if side == "baseline" else "baseline"

        def callback(message):
            stamp = message.header.stamp.to_nsec()
            with lock:
                peer = pending[other].pop(stamp, None)
                if peer is None:
                    pending[side][stamp] = message
                    while len(pending[side]) > 4:
                        pending[side].popitem(last=False)
                    return
            baseline, improved = (message, peer) if side == "baseline" else (peer, message)
            if baseline.header.frame_id != improved.header.frame_id:
                rospy.logwarn("Map frame mismatch at scan %s", baseline.header.stamp)
                return
            try:
                old_keys = voxel_keys(baseline, origin, resolution)
                new_keys = voxel_keys(improved, origin, resolution)
                removed = np.setdiff1d(old_keys, new_keys, assume_unique=True)
            except (KeyError, ValueError) as error:
                rospy.logerr("Could not compare D-Map snapshots: %s", error)
                return
            publisher.publish(point_cloud(baseline.header.stamp, baseline.header.frame_id, removed, origin, resolution))
            matched[0] += 1
            rospy.loginfo(
                "scan=%.3f baseline=%d improved=%d baseline_only=%d paired=%d",
                baseline.header.stamp.to_sec(), len(old_keys), len(new_keys), len(removed), matched[0]
            )

        return callback

    rospy.Subscriber("/baseline/dmap_gridmap", PointCloud2, receive("baseline"), queue_size=1, buff_size=64 * 1024 * 1024)
    rospy.Subscriber("/improved/dmap_gridmap", PointCloud2, receive("improved"), queue_size=1, buff_size=64 * 1024 * 1024)
    rospy.spin()


if __name__ == "__main__":
    main()
