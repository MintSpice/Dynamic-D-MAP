#!/usr/bin/env python3
"""Validate weighted native exports, one map at a time, without reading GT.

Adapted from kitti_benchmark/validate_saved_exports.py; native XYZ/bag checks unchanged.

Usage: OPENBLAS_NUM_THREADS=1 /usr/bin/python3 validate_saved_exports.py EXPERIMENT

Uncompressed ROS snapshots and PCD files are memory-mapped. XYZ comparisons
and native-center reconstruction use 100,000-point chunks; only the current
map's integer keys are retained for an in-place uniqueness check. The report
is created only after all manifest variants pass and never replaces a report.
"""
import argparse
import math
import re
from pathlib import Path
import hashlib
import json
import mmap
import resource
import struct

import numpy as np
import yaml


CHUNK_POINTS = 100_000
STALE_FIELDS = {'stale_remove_en', 'stale_check_range', 'stale_depth_margin',
                'stale_score_threshold', 'stale_reset_seconds'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for data in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(data)
    return digest.hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text())


def bag_header(buffer, start, end):
    result = {}
    while start < end:
        require(start + 4 <= end, "Truncated bag header field length")
        size = struct.unpack_from("<I", buffer, start)[0]
        start += 4
        require(start + size <= end, "Truncated bag header field")
        name, value = buffer[start:start + size].split(b"=", 1)
        result[name.decode("ascii")] = value
        start += size
    require(start == end, "Incorrect bag header length")
    return result


def read_bag_cloud(path):
    """Parse one uncompressed ROS1 PointCloud2 snapshot without copying its data.

    The serialization layout is the installed ROS Noetic PointCloud2 layout.
    This parser was also checked against both existing old/new AV2 smoke outputs.
    """
    with Path(path).open("rb") as stream:
        buffer = mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ)
    require(buffer[:13] == b"#ROSBAG V2.0\n", "Expected ROS bag v2")
    connections, messages = {}, []

    def records(start, end, nested=False):
        while start < end:
            require(start + 4 <= end, "Truncated bag record")
            size = struct.unpack_from("<I", buffer, start)[0]
            header_end = start + 4 + size
            require(header_end + 4 <= end, "Truncated bag record header")
            header = bag_header(buffer, start + 4, header_end)
            data_size = struct.unpack_from("<I", buffer, header_end)[0]
            data_start = header_end + 4
            stop = data_start + data_size
            require(stop <= end, "Truncated bag record payload")
            operation = header["op"][0]
            if operation == 5:
                require(not nested, "Unexpected nested bag chunk")
                require(header["compression"] == b"none", "Expected uncompressed snapshot")
                require(struct.unpack("<I", header["size"])[0] == data_size,
                        "Chunk size mismatch")
                records(data_start, stop, True)
            elif operation == 7:
                identifier = struct.unpack("<I", header["conn"])[0]
                details = bag_header(buffer, data_start, stop)
                connection = (header["topic"].decode(), details["type"].decode())
                require(identifier not in connections or connections[identifier] == connection,
                        "Conflicting bag connection records")
                connections[identifier] = connection
            elif operation == 2:
                messages.append((header, data_start, data_size))
            start = stop
        require(start == end, "Incorrect bag record boundary")

    records(13, len(buffer))
    require(len(messages) == 1, "Snapshot must contain exactly one message")
    header, position, serialized_size = messages[0]
    connection = connections[struct.unpack("<I", header["conn"])[0]]
    require(connection == ("/dmap_gridmap", "sensor_msgs/PointCloud2"),
            "Unexpected snapshot topic or message type")
    message_start = position
    _, seconds, nanoseconds = struct.unpack_from("<3I", buffer, position)
    position += 12

    def string_at(position):
        size = struct.unpack_from("<I", buffer, position)[0]
        position += 4
        return buffer[position:position + size].decode(), position + size

    frame, position = string_at(position)
    height, width = struct.unpack_from("<2I", buffer, position)
    position += 8
    field_count = struct.unpack_from("<I", buffer, position)[0]
    position += 4
    fields = []
    for _ in range(field_count):
        name, position = string_at(position)
        offset, datatype, count = struct.unpack_from("<IBI", buffer, position)
        position += 9
        fields.append((name, offset, datatype, count))
    big_endian, point_step, row_step = struct.unpack_from("<BII", buffer, position)
    position += 9
    data_size = struct.unpack_from("<I", buffer, position)[0]
    position += 4
    require(not big_endian, "Expected little-endian cloud")
    require(height == 1 and width > 0, "Expected nonempty unorganized cloud")
    require(row_step >= width * point_step and data_size == row_step * height,
            "Incorrect PointCloud2 row layout")
    require(position + data_size + 1 == message_start + serialized_size,
            "Incorrect PointCloud2 serialization size")
    lookup = {field[0]: field for field in fields}
    require(len(lookup) == len(fields), "Duplicate PointCloud2 field names")
    require(all(key in lookup and lookup[key][2:] == (7, 1) for key in ("x", "y", "z")),
            "Expected scalar float32 XYZ fields")
    require(all(lookup[key][1] + 4 <= point_step for key in ("x", "y", "z")),
            "XYZ field exceeds point stride")
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": ["<f4"] * 3,
        "offsets": [lookup[key][1] for key in ("x", "y", "z")],
        "itemsize": point_step,
    })
    points = np.ndarray((height, width), dtype=dtype, buffer=buffer,
                        offset=position, strides=(row_step, point_step))
    info = {
        "frame_id": frame,
        "stamp_ns": seconds * 1_000_000_000 + nanoseconds,
        "bag_stamp_ns": (struct.unpack("<II", header["time"])[0] * 1_000_000_000
                         + struct.unpack("<II", header["time"])[1]),
        "layout": {
            "fields": fields, "height": height, "width": width,
            "point_step": point_step, "row_step": row_step,
            "is_bigendian": bool(big_endian), "is_dense": bool(buffer[position + data_size]),
        },
    }
    return buffer, points, info


def read_pcd(path):
    with Path(path).open("rb") as stream:
        header = {}
        while True:
            line = stream.readline()
            require(bool(line), "Missing PCD DATA header")
            parts = line.decode("ascii").split()
            if parts and not parts[0].startswith("#"):
                header[parts[0]] = parts[1:]
            if parts and parts[0] == "DATA":
                offset = stream.tell()
                break
    expected = {"FIELDS": ["x", "y", "z"], "SIZE": ["4"] * 3,
                "TYPE": ["F"] * 3, "COUNT": ["1"] * 3, "DATA": ["binary"]}
    require(all(header.get(key) == value for key, value in expected.items()),
            "Expected native binary float32 XYZ PCD")
    count = int(header["POINTS"][0])
    require(count > 0 and int(header["WIDTH"][0]) * int(header["HEIGHT"][0]) == count,
            "Incorrect PCD dimensions")
    require(Path(path).stat().st_size == offset + 12 * count, "Incorrect PCD payload size")
    return np.memmap(path, dtype="<f4", mode="r", offset=offset, shape=(count, 3))


def validate_variant(variant, root, experiment, shared_params, binary_hashes,
                     expected_scans, final_stamp, origin, resolution, sizes):
    directory = resolve_path(root, variant["directory"])
    name = variant["name"]
    require(directory.parent == root and directory.name == name,
            "Variant directory is outside this experiment or has a different name")
    requested = (float(variant["range_m"]), float(variant["score_threshold"]))
    config = yaml.safe_load((directory / "effective_params.yaml").read_text())
    require("stale_miss_threshold" not in config, name + ": legacy count setting present")
    require(config == yaml.safe_load((directory / "params.yaml").read_text()),
            name + ": requested and effective parameters differ")
    def spatial_config(values):
        result = {key: value for key, value in values.items()
                  if key not in STALE_FIELDS and key != 'log_name'}
        result.setdefault('sliding_thres', 10.0)
        return result
    require(spatial_config(config) == spatial_config(shared_params),
            name + ": shared parameters differ from canonical input")
    require(config["stale_remove_en"] is True and config["stale_check_range"] == requested[0]
            and type(config["stale_score_threshold"]) in (int, float)
            and config["stale_score_threshold"] == requested[1]
            and config["stale_depth_margin"] == experiment["stale_depth_margin_m"]
            and config["stale_reset_seconds"] == experiment["stale_reset_seconds"],
            name + ": incorrect stale-removal settings")
    require(config["log_name"] == str(directory / "timing"), name + ": incorrect log path")
    recorded_hashes = {}
    for line in (directory / "binary_sha256.txt").read_text().splitlines():
        digest, path = line.split(maxsplit=1)
        recorded_hashes[str(resolve_path(root, path))] = digest
    require(recorded_hashes == binary_hashes, name + ": recorded binaries differ")
    library = next(path for path in binary_hashes if Path(path).name == 'libdmap_lib.so')
    linked = (directory / 'linked_libraries.txt').read_text()
    require('libdmap_lib.so => ' + library + ' ' in linked,
            name + ": linked mapping library differs from the pinned library")
    normalized_config = {key: value for key, value in config.items()
                         if key not in ("stale_check_range", "stale_score_threshold", "log_name")}

    feed = read_json(directory / "dynamic_final.bag.json")
    metadata = read_json(directory / "dynamic_final.json")
    require(feed["processed_scans"] == expected_scans
            and feed["last_scan_stamp_ns"] == final_stamp
            and feed["frame_id"] == "world" and feed["max_cloud_odom_gap_ms"] == 0,
            name + ": incomplete scan acknowledgements or mismatched input stamps")
    require(metadata["frame_id"] == "world" and metadata["stamp_ns"] == final_stamp
            and metadata["pcd_downsampled"] is False, name + ": incorrect export metadata")
    require(Path(metadata['pcd']).resolve() == (directory / 'dynamic_final.pcd').resolve()
            and Path(metadata['input_bag']).resolve() == (directory / 'dynamic_final.bag').resolve()
            and metadata['topic'] == '/dmap_gridmap', name + ': incorrect export paths or topic')
    with (directory / "timing.csv").open() as stream:
        next(stream)
        timing_rows = sum(bool(line.strip()) for line in stream)
    require(timing_rows == expected_scans, name + ": timing row count differs")
    stale_records = re.findall(r'\[StaleVoxel\] .*?removed=(\d+),?\s+update=([0-9.]+)ms',
                               (directory / 'dmap.log').read_text())
    require(len(stale_records) == expected_scans, name + ': stale-stage record count differs')
    score_markers = re.findall(r'evidence=ray_length_weight score_threshold=([0-9.eE+-]+)',
                              (directory / 'dmap.log').read_text())
    require(len(score_markers) == 1 and float(score_markers[0]) == requested[1],
            name + ': weighted score startup marker differs')

    bag_buffer, bag_points, info = read_bag_cloud(directory / "dynamic_final.bag")
    pcd_points = read_pcd(directory / "dynamic_final.pcd")
    count = len(pcd_points)
    require(info["frame_id"] == "world" and info["stamp_ns"] == info["bag_stamp_ns"] == final_stamp,
            name + ": incorrect snapshot frame or timestamp")
    require(count == info["layout"]["width"] == metadata["point_count"]
            == feed["final_voxel_messages"], name + ": point counts differ")
    keys = np.empty(count, dtype=np.int64)
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    for start in range(0, count, CHUNK_POINTS):
        stop = min(start + CHUNK_POINTS, count)
        xyz = pcd_points[start:stop]
        require(np.isfinite(xyz).all(), name + ": nonfinite XYZ")
        require(all(np.array_equal(bag_points[0, start:stop][key], xyz[:,axis])
                    for axis, key in enumerate(("x", "y", "z"))),
                name + ": bag and PCD XYZ differ")
        indices = np.rint((xyz.astype(np.float64) - origin.astype(np.float64)
                           - float(resolution) / 2) / float(resolution)).astype(np.int64)
        reconstructed = ((indices.astype(np.float32) * resolution + origin).astype(np.float64)
                         + float(resolution) / 2).astype(np.float32)
        require(np.array_equal(reconstructed, xyz), name + ": XYZ is not exact native centers")
        require((indices >= 0).all() and (indices < sizes).all(),
                name + ": voxel indices exceed fixed bounds")
        keys[start:stop] = (indices[:,0] * sizes[1] + indices[:,1]) * sizes[2] + indices[:,2]
        lower = np.minimum(lower, xyz.min(axis=0))
        upper = np.maximum(upper, xyz.max(axis=0))
    del xyz, bag_points
    pcd_points._mmap.close()
    del pcd_points
    bag_buffer.close()
    keys.sort()
    require(not np.any(keys[1:] == keys[:-1]), name + ": duplicate native voxel centers")
    del keys
    require(lower.tolist() == metadata["bounds_min_xyz_m"]
            and upper.tolist() == metadata["bounds_max_xyz_m"], name + ": incorrect export bounds")
    record = {
        "variant": name, "range_m": requested[0], "score_threshold": requested[1],
        "margin_m": float(config["stale_depth_margin"]),
        "insertion_range_m": float(config["FOV_depth"]), "points": count,
        "processed_scans": expected_scans, "timing_rows": timing_rows,
        "frame_id": "world", "final_stamp_ns": final_stamp,
        "bag_message_count": 1, "bag_pcd_exact": True,
        "finite_unique_native_centers": True, "exact_native_center_reconstruction": True,
        "shared_config_matches": True, "correct_range_score_threshold": True,
        "binary_hashes": recorded_hashes,
        "pcd_sha256": sha256(directory / "dynamic_final.pcd"),
        "bag_sha256": sha256(directory / "dynamic_final.bag"),
        "effective_params_sha256": sha256(directory / "effective_params.yaml"),
        "cloud_layout": info["layout"],
        "audit_peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0,
    }
    print(json.dumps({"variant": name, "status": "passed", "points": count,
                      "audit_peak_rss_mib": record["audit_peak_rss_mib"]}), flush=True)
    return record, normalized_config


def resolve_path(root, value):
    path = Path(value)
    return (path if path.is_absolute() else root / path).resolve()


def check_manifest(experiment, input_manifest):
    require(experiment['algorithm'] == 'ray_length_weighted_free_evidence', 'Expected weighted algorithm')
    variants = experiment['variants']
    require(isinstance(variants, list) and variants, 'Expected a nonempty variant list')
    names, pairs = [], []
    for variant in variants:
        name, radius, count = variant['name'], variant['range_m'], variant['score_threshold']
        require(isinstance(name, str) and name.strip() and Path(name).name == name,
                'Invalid variant name')
        require(type(radius) in (int, float) and math.isfinite(radius) and radius > 0
                and type(count) in (int, float) and math.isfinite(count) and count > 0, 'Invalid range/score threshold setting')
        names.append(name)
        pairs.append((float(radius), count))
    require(len(set(names)) == len(names) and len(set(pairs)) == len(pairs),
            'Duplicate variant name or range/score threshold pair')
    require(set(experiment['stale_check_ranges_m']) == {r for r, _ in pairs}
            and set(experiment['score_thresholds']) == {c for _, c in pairs},
            'Declared ranges/score thresholds differ from variants')
    if 'requested_range_score_threshold_pairs' in experiment:
        requested = experiment['requested_range_score_threshold_pairs']
        require(len(requested) == len(pairs)
                and {tuple(pair) for pair in requested} == set(pairs),
                'Explicit requested combinations differ from variants')
    margin = experiment['stale_depth_margin_m']
    reset = experiment['stale_reset_seconds']
    require(type(margin) in (int, float) and math.isfinite(margin) and margin > 0,
            'Expected a positive finite declared margin')
    require(type(reset) in (int, float) and math.isfinite(reset) and reset > 0,
            'Expected a positive finite reset duration')
    require(experiment['execution']['jobs'] == 1,
            'This audit requires the authorized sequential experiment manifest')
    expected_scans = input_manifest['scan_count']
    frames = input_manifest['frames']
    require(type(expected_scans) is int and expected_scans > 0
            and expected_scans == len(frames) == experiment['scan_count'],
            'Incorrect canonical scan count')
    require(len({frame['file'] for frame in frames}) == expected_scans,
            'Duplicate source frame names')
    stamps = [frame['stamp_ns'] for frame in frames]
    require(all(type(stamp) is int and stamp > 0 for stamp in stamps)
            and all(a < b for a, b in zip(stamps, stamps[1:])),
            'Nonpositive or non-increasing input timestamps')
    require(all(type(frame['points']) is int and frame['points'] > 0 for frame in frames)
            and sum(frame['points'] for frame in frames) == input_manifest['input_point_count'],
            'Incorrect canonical input point count')
    require(experiment['timestamp_policy'] == input_manifest['timestamp_policy'],
            'Experiment and canonical timestamp policies differ')
    return expected_scans, stamps[-1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    args = parser.parse_args()
    root = args.experiment.resolve()
    target = root / 'mapping_validation.json'
    require(not target.exists(), 'Refusing to overwrite an existing mapping validation')
    experiment_path = root / 'experiment_manifest.json'
    experiment = read_json(experiment_path)
    input_manifest_path = resolve_path(root, experiment['input_manifest'])
    input_manifest = read_json(input_manifest_path)
    expected_scans, final_stamp = check_manifest(experiment, input_manifest)
    variants = experiment['variants']
    for variant in variants:
        directory = resolve_path(root, variant['directory'])
        require((directory / 'dynamic_final.json').is_file(),
                'Run only after all exports finish: missing ' + variant['name'])
    canonical_path = resolve_path(root, experiment['input_bag'])
    canonical_hash = sha256(canonical_path)
    require(canonical_hash == experiment['input_bag_sha256'], 'Canonical input bag hash differs')

    binary_hashes = {str(resolve_path(root, path)): digest
                     for path, digest in experiment['dynamic_binaries_sha256'].items()}
    executable = resolve_path(root, experiment['mapping_executable'])
    require(len(binary_hashes) == 2 and str(executable) in binary_hashes
            and sum(Path(path).name == 'libdmap_lib.so' for path in binary_hashes) == 1,
            'Expected one pinned mapping executable and one core library')
    require(all(isinstance(digest, str) and re.fullmatch(r'[0-9a-f]{64}', digest)
                for digest in binary_hashes.values()), 'Invalid binary SHA256 pin')
    require(all(sha256(path) == digest for path, digest in binary_hashes.items()),
            'Current executable/library hashes differ from recorded pins')
    provenance = {}
    for path_key, digest_key in [
            ('sensor_provenance', 'sensor_provenance_sha256'),
            ('snapshot_build_provenance', 'snapshot_build_provenance_sha256'),
            ('snapshot_equivalence_validation', 'snapshot_equivalence_validation_sha256')]:
        if path_key in experiment or digest_key in experiment:
            require(path_key in experiment and digest_key in experiment,
                    'Incomplete provenance pair: ' + path_key)
            path = resolve_path(root, experiment[path_key])
            require(sha256(path) == experiment[digest_key], path_key + ': provenance hash differs')
            provenance[path_key] = {'path': str(path), 'sha256': experiment[digest_key]}

    shared_path = resolve_path(root, experiment['baseline_params'])
    shared = yaml.safe_load(shared_path.read_text())
    require(shared['map_res_min'] == experiment['map_resolution_m'] == 0.1
            and shared['FOV_depth'] == experiment['occupied_insertion_range_m'] == 50.0
            and shared['point_frame'] == shared['fixed_frame'] == 'world'
            and shared['sliding_en'] is False, 'Unexpected common map settings')
    environment = np.asarray(shared['environment'], dtype=np.float32)
    require(environment.shape == (6,) and np.isfinite(environment).all(), 'Invalid map bounds')
    origin = environment[:3]
    resolution = np.float32(shared['map_res_min'])
    sizes = np.ceil((environment[3:] - origin) / resolution).astype(np.int64)
    require((sizes > 0).all() and math.prod(map(int, sizes)) <= np.iinfo(np.int64).max,
            'Invalid or overflowing native grid')
    records, normalized_reference = [], None
    for variant in variants:
        record, normalized = validate_variant(variant, root, experiment, shared, binary_hashes,
                                              expected_scans, final_stamp, origin, resolution, sizes)
        if normalized_reference is None:
            normalized_reference = normalized
        else:
            require(normalized == normalized_reference,
                    variant['name'] + ': config differs beyond range/score threshold/log path')
        records.append(record)

    report = {
        'status': 'passed', 'sweep': str(root),
        'scope': 'Independent artifact audit; no GT aggregation or mapper execution',
        'expected_variants': len(variants), 'verified_variants': len(records), 'variants': records,
        'canonical_bag_sha256': canonical_hash, 'canonical_bag_hash_verified': True,
        'experiment_manifest_sha256': sha256(experiment_path),
        'input_manifest_sha256': sha256(input_manifest_path),
        'baseline_params_sha256': sha256(shared_path), 'provenance': provenance,
        'parameters_differ_only_in_range_score_threshold_and_log_path': True,
        'chunk_points': CHUNK_POINTS,
        'audit_peak_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0,
        'validator_sha256': sha256(__file__),
    }
    with target.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'status': 'passed', 'verified_variants': len(records),
                      'saved': str(target), 'audit_peak_rss_mib': report['audit_peak_rss_mib']}), flush=True)


if __name__ == '__main__':
    main()
