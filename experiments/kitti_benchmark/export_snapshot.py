#!/usr/bin/env python3
"""Export one final D-Map snapshot without changing its voxel-center coordinates."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag
from sensor_msgs.msg import PointField


TOPIC = "/dmap_gridmap"


def pointcloud_xyz(message):
    """Respect PointCloud2 field offsets, endian order, and row/point padding."""
    if message.width <= 0 or message.height <= 0:
        raise ValueError("Final map is empty")
    if message.point_step <= 0 or message.row_step < message.width * message.point_step:
        raise ValueError("Invalid PointCloud2 point_step or row_step")
    if len(message.data) != message.height * message.row_step:
        raise ValueError("PointCloud2 data size does not match height * row_step")

    fields = {}
    for field in message.fields:
        if field.name in ("x", "y", "z"):
            if field.name in fields:
                raise ValueError("Duplicate coordinate field: {}".format(field.name))
            fields[field.name] = field
    if set(fields) != {"x", "y", "z"}:
        raise ValueError("Final map must contain x, y, and z fields")

    endian = ">" if message.is_bigendian else "<"
    formats, offsets = [], []
    sizes = {PointField.FLOAT32: 4, PointField.FLOAT64: 8}
    for name in ("x", "y", "z"):
        field = fields[name]
        if field.count != 1 or field.datatype not in sizes:
            raise ValueError("Coordinate {} must be a scalar float".format(name))
        size = sizes[field.datatype]
        if field.offset < 0 or field.offset + size > message.point_step:
            raise ValueError("Coordinate field extends outside point_step")
        formats.append(endian + "f" + str(size))
        offsets.append(field.offset)

    dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats,
                      "offsets": offsets, "itemsize": message.point_step})
    structured = np.ndarray((message.height, message.width), dtype=dtype,
                            buffer=message.data,
                            strides=(message.row_step, message.point_step))
    # Float32 native snapshots stay float32; float64 coordinates remain lossless.
    output_dtype = "<f8" if any(sizes[fields[n].datatype] == 8 for n in fields) else "<f4"
    xyz = np.empty((message.width * message.height, 3), dtype=output_dtype)
    for axis, name in enumerate(("x", "y", "z")):
        xyz[:, axis] = structured[name].reshape(-1)
    if not np.isfinite(xyz).all():
        raise ValueError("Final map contains nonfinite coordinates; export aborted")
    return xyz


def save_pcd(path, xyz):
    size = xyz.dtype.itemsize
    count = len(xyz)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        "FIELDS x y z\nSIZE {size} {size} {size}\nTYPE F F F\nCOUNT 1 1 1\n"
        "WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS {count}\nDATA binary\n"
    ).format(size=size, count=count)
    with path.open("wb") as output:
        output.write(header.encode("ascii"))
        output.write(xyz.tobytes(order="C"))


def save_preview(path, xyz, title="Original D-Map"):
    preview_count = min(len(xyz), 200000)
    indices = np.linspace(0, len(xyz) - 1, preview_count, dtype=np.int64)
    preview = xyz[indices]
    low, high = np.percentile(preview[:, 2], [2, 98])
    if high <= low:
        high = low + 1.0
    fig, axes = plt.subplots(2, 1, figsize=(13, 9), constrained_layout=True)
    for ax, vertical_axis, view_title, ylabel in (
        (axes[0], 1, "Top view", "Y [m]"),
        (axes[1], 2, "Elevation view", "Z [m]"),
    ):
        scatter = ax.scatter(preview[:, 0], preview[:, vertical_axis],
                             c=preview[:, 2], cmap="viridis", vmin=low, vmax=high,
                             s=0.25, linewidths=0, rasterized=True)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(view_title)
        ax.set_xlabel("X [m]")
        ax.set_ylabel(ylabel)
        ax.set_facecolor("#f5f6f8")
        ax.grid(alpha=0.2)
    fig.suptitle("{} final occupied map | {:,} voxel centers".format(title, len(xyz)))
    colorbar = fig.colorbar(scatter, ax=axes, shrink=0.8, pad=0.02)
    colorbar.set_label("Height Z [m] (color scale clipped at 2nd/98th percentiles)")
    fig.savefig(str(path), dpi=160)
    plt.close(fig)
    return preview_count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_bag", type=Path)
    parser.add_argument("output_prefix", type=Path,
                        help="Writes PREFIX.pcd, PREFIX.png, and PREFIX.json")
    parser.add_argument("--title", default="Original D-Map",
                        help="Method/variant label for the preview and metadata")
    args = parser.parse_args()
    prefix = str(args.output_prefix)
    outputs = {extension: Path(prefix + "." + extension) for extension in ("pcd", "png", "json")}
    for path in outputs.values():
        if path.exists():
            raise FileExistsError("Refusing to overwrite {}".format(path))
    args.output_prefix.parent.mkdir(parents=True, exist_ok=True)

    with rosbag.Bag(str(args.input_bag), "r") as bag:
        snapshots = list(bag.read_messages(topics=[TOPIC]))
    if len(snapshots) != 1:
        raise ValueError("Expected exactly one {} snapshot, found {}".format(TOPIC, len(snapshots)))
    message = snapshots[0].message
    xyz = pointcloud_xyz(message)
    save_pcd(outputs["pcd"], xyz)
    preview_count = save_preview(outputs["png"], xyz, title=args.title)
    metadata = {
        "title": args.title,
        "input_bag": str(args.input_bag.resolve()),
        "topic": TOPIC,
        "point_count": len(xyz),
        "frame_id": message.header.frame_id,
        "stamp_ns": message.header.stamp.to_nsec(),
        "bounds_min_xyz_m": xyz.min(axis=0).tolist(),
        "bounds_max_xyz_m": xyz.max(axis=0).tolist(),
        "point_representation": "Native D-Map occupied voxel centers; no coordinate projection or filtering",
        "pcd_downsampled": False,
        "preview_sample_count": preview_count,
        "pcd": str(outputs["pcd"].resolve()),
        "preview": str(outputs["png"].resolve()),
    }
    outputs["json"].write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
