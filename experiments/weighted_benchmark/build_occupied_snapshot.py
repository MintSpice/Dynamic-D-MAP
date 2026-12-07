#!/usr/bin/env python3
"""Build one isolated occupied-only wrapper against a validated weighted core.

This program compiles and links only. It never launches ROS or a mapper. Run it
under the experiment's stop_on_oom.py guard for immediate process-group shutdown
on an OOM; the local counter check also prevents advancing to another command.
"""

import argparse
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess


REPO = Path(__file__).resolve().parents[2]
SOURCE = REPO / 'dmap_dynamic_ws/src/D-Map/src/DMap_example.cpp'
REFERENCE = REPO / 'experiments/occupied_snapshot'
CORE_SOURCE_PREFIX = 'dmap_dynamic_ws/src/D-Map/include/D-Map/'
CORE_SOURCE_NAMES = ('D-Map.cpp', 'D-Map.h', 'GridMap.cpp', 'GridMap.h',
                     'config.cpp', 'config.h')
ORIGINAL_CALLBACK = '''void ExperimentSnapshotCallback(const std_msgs::EmptyConstPtr &) {
\tVisualization();
}'''
OCCUPIED_CALLBACK = '''void ExperimentSnapshotCallback(const std_msgs::EmptyConstPtr &) {
\tconst ros::Time output_stamp = SYNC_MAP_STAMP_EN ? last_updated : ros::Time::now();
\tPointClouds occupied_vis;
\tdmap_->occupied_pointcloud_visualize(occupied_vis.points);
\tsensor_msgs::PointCloud2 output_occupied;
\tpcl::toROSMsg(occupied_vis, output_occupied);
\toutput_occupied.header.stamp = output_stamp;
\toutput_occupied.header.frame_id = fixed_frame.c_str();
\tdmap_gridmap_pub.publish(output_occupied);
}'''


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def repo_path(value):
    path = Path(value).expanduser()
    return (path if path.is_absolute() else REPO / path).resolve()


def check_pins(pins):
    for path, expected in pins.items():
        if not isinstance(expected, str) or not re.fullmatch(r'[0-9a-f]{64}', expected):
            raise ValueError('Invalid SHA256 pin for {}'.format(path))
        if sha256(path) != expected:
            raise ValueError('Pinned input changed: {}'.format(path))


def add_manifest_pins(pins, entries, label):
    if not isinstance(entries, dict) or not entries:
        raise ValueError('Missing or empty {} pins'.format(label))
    for name, digest in entries.items():
        path = repo_path(name)
        if path in pins and pins[path] != digest:
            raise ValueError('Conflicting pins for {}'.format(path))
        pins[path] = digest


def oom_count():
    for line in Path('/proc/vmstat').read_text().splitlines():
        key, value = line.split()
        if key == 'oom_kill':
            return int(value)
    raise RuntimeError('Kernel OOM counter unavailable')


def parse_flags(text):
    flags = {}
    for line in text.splitlines():
        if ' = ' in line:
            key, value = line.split(' = ', 1)
            if key in flags:
                raise ValueError('Duplicate compiler flag variable {}'.format(key))
            flags[key] = shlex.split(value)
    for name in ('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS'):
        if name not in flags:
            raise ValueError('Missing compiler flag variable {}'.format(name))
    include = '-I' + str(REPO / 'dmap_dynamic_ws/src/D-Map/include')
    if flags['CXX_INCLUDES'].count(include) != 1:
        raise ValueError('Weighted build does not use the pinned source headers')
    if '# compile CXX with /usr/bin/c++' not in text:
        raise ValueError('Unexpected compiler in flags.make')
    return flags


def preflight(weighted_build):
    validation_path = weighted_build / 'validation.json'
    validation = json.loads(validation_path.read_text())
    if (validation.get('state') != 'validated' or
            validation.get('implementation') != 'ray_length_weighted_free_evidence' or
            validation.get('threshold_parameter') != 'stale_score_threshold'):
        raise ValueError('Expected a validated weighted-score implementation')
    tests = validation.get('unit_tests', {})
    if tests.get('failures') != 0 or tests.get('passed', 0) < 1:
        raise ValueError('Weighted core must have passing unit tests')
    build_root = (weighted_build / 'build').resolve()
    if repo_path(validation['build_directory']) != build_root:
        raise ValueError('validation.json belongs to a different build directory')
    build_directory = build_root / 'D-Map'
    core_library = weighted_build / 'devel/lib/libdmap_lib.so'
    weighted_example = weighted_build / 'devel/lib/dmap/example'
    flags_path = build_directory / 'CMakeFiles/example.dir/flags.make'
    link_path = build_directory / 'CMakeFiles/example.dir/link.txt'
    reference_provenance_path = REFERENCE / 'provenance.json'
    reference_provenance = json.loads(reference_provenance_path.read_text())
    reference_source = REFERENCE / 'DMap_example.cpp'

    source_pins = validation.get('source_files', {})
    for name in CORE_SOURCE_NAMES:
        if CORE_SOURCE_PREFIX + name not in source_pins:
            raise ValueError('Missing weighted core/header pin for {}'.format(name))
    pins = {}
    add_manifest_pins(pins, source_pins, 'source_files')
    add_manifest_pins(pins, validation.get('new_binaries'), 'new_binaries')
    for path in (core_library, weighted_example):
        if path not in pins:
            raise ValueError('Validated binary pin missing: {}'.format(path))
    historical = validation.get('historical_binaries_unchanged')
    add_manifest_pins(pins, historical, 'historical_binaries_unchanged')
    for name in ('catkin_ws/devel/lib/libdmap_lib.so', 'catkin_ws/devel/lib/dmap/example',
                 'dmap_dynamic_ws/devel/lib/libdmap_lib.so',
                 'dmap_dynamic_ws/devel/lib/dmap/example', 'experiments/occupied_snapshot/example'):
        if name not in historical:
            raise ValueError('Missing historical binary pin for {}'.format(name))
    add_manifest_pins(pins, reference_provenance.get('original_files_sha256'),
                      'original occupied-snapshot inputs')
    if repo_path(reference_provenance['source']) != reference_source:
        raise ValueError('Unexpected reference occupied-snapshot source path')
    if repo_path(reference_provenance['executable']) != REFERENCE / 'example':
        raise ValueError('Unexpected reference occupied-snapshot executable path')
    add_manifest_pins(pins, {str(reference_source): reference_provenance['source_sha256'],
                            str(REFERENCE / 'example'): reference_provenance['executable_sha256']},
                      'occupied-snapshot reference')
    for path in (validation_path, reference_provenance_path, flags_path, link_path,
                 REFERENCE / 'build.py', Path(__file__).resolve()):
        pins[path] = sha256(path)
    check_pins(pins)

    original = SOURCE.read_text()
    if original.count(ORIGINAL_CALLBACK) != 1:
        raise ValueError('Expected exactly one original snapshot callback')
    modified = original.replace(ORIGINAL_CALLBACK, OCCUPIED_CALLBACK, 1)
    if modified.encode('utf-8') != reference_source.read_bytes():
        raise ValueError('Callback-only patch differs from the existing occupied-only wrapper')
    flags_text = flags_path.read_text()
    link_text = link_path.read_text()
    flags = parse_flags(flags_text)
    link_command = shlex.split(link_text)
    old_object = 'CMakeFiles/example.dir/src/DMap_example.cpp.o'
    if (not link_command or link_command[0] != '/usr/bin/c++' or
            link_command.count(old_object) != 1 or
            link_command.count(str(weighted_example)) != 1 or
            link_command.count(str(core_library)) != 1 or
            link_command.count('-o') != 1 or
            link_command[link_command.index('-o') + 1] != str(weighted_example)):
        raise ValueError('Unexpected weighted example link command')
    libraries = [Path(token).resolve() for token in link_command
                 if token.endswith('/libdmap_lib.so')]
    if libraries != [core_library]:
        raise ValueError('Link command references an unexpected D-Map core')
    check_pins(pins)
    return {'validation_path': validation_path, 'pins': pins,
            'historical_pins': {str(repo_path(k)): v for k, v in historical.items()},
            'build_directory': build_directory, 'core_library': core_library,
            'weighted_example': weighted_example, 'flags_path': flags_path, 'link_path': link_path,
            'original': original, 'modified': modified, 'flags_text': flags_text,
            'link_text': link_text, 'flags': flags, 'link_command': link_command,
            'old_object': old_object, 'reference_source': reference_source}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n')


def build(weighted_build, output):
    if output.exists() or output.is_symlink():
        raise FileExistsError('Refusing to overwrite output directory {}'.format(output))
    inputs = preflight(weighted_build)
    initial_oom = oom_count()
    output.mkdir(parents=True, exist_ok=False)
    source = output / 'DMap_example.cpp'
    obj = output / 'DMap_example.cpp.o'
    executable = output / 'example'
    source.write_text(inputs['modified'])
    (output / 'DMap_example.original.cpp').write_text(inputs['original'])
    (output / 'weighted_validation.json').write_bytes(inputs['validation_path'].read_bytes())
    (output / 'weighted_flags.make').write_text(inputs['flags_text'])
    (output / 'weighted_link.txt').write_text(inputs['link_text'])
    patch = output / 'snapshot_only.patch'
    patch.write_text(''.join(difflib.unified_diff(
        inputs['original'].splitlines(keepends=True), inputs['modified'].splitlines(keepends=True),
        fromfile=str(SOURCE), tofile=str(source))))
    flags = inputs['flags']
    compile_command = ['/usr/bin/c++'] + flags['CXX_DEFINES'] + flags['CXX_INCLUDES'] + flags['CXX_FLAGS']
    compile_command += ['-o', str(obj), '-c', str(source)]
    link_command = inputs['link_command'][:]
    link_command[link_command.index(inputs['old_object'])] = str(obj)
    link_command[link_command.index(str(inputs['weighted_example']))] = str(executable)
    commands = [compile_command, link_command]
    commands_path = output / 'build_commands.json'
    write_json(commands_path, {'cwd': str(inputs['build_directory']), 'commands': commands})
    (output / 'build_commands.sh').write_text('\n'.join([
        '#!/usr/bin/env bash', 'set -euo pipefail',
        'cd -- ' + shlex.quote(str(inputs['build_directory']))] +
        [shlex.join(command) for command in commands]) + '\n')
    write_json(output / 'input_sha256.json', {str(p): h for p, h in inputs['pins'].items()})
    with (output / 'build.log').open('w') as log:
        for description, command in zip(('Compiling wrapper', 'Linking wrapper'), commands):
            if oom_count() != initial_oom:
                raise RuntimeError('New kernel OOM; stopping without retry')
            check_pins(inputs['pins'])
            print(description, flush=True)
            result = subprocess.run(command, cwd=inputs['build_directory'],
                                    stdout=log, stderr=subprocess.STDOUT)
            if oom_count() != initial_oom:
                raise RuntimeError('New kernel OOM during build; stopping without retry')
            if result.returncode:
                raise RuntimeError('Build failed with code {}; see {}'.format(
                    result.returncode, output / 'build.log'))
    check_pins(inputs['pins'])
    core_library = inputs['core_library']
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = str(core_library.parent) + (
        ':' + env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else '')
    linked = subprocess.check_output(['ldd', str(executable)], env=env, text=True)
    linked_path = output / 'linked_libraries.txt'
    linked_path.write_text(linked)
    resolved = re.findall(r'^\s*libdmap_lib\.so\s+=>\s+(\S+)', linked, re.MULTILINE)
    if resolved != [str(core_library)] or 'not found' in linked:
        raise ValueError('Wrapper has missing libraries or resolves an unexpected D-Map core')
    check_pins(inputs['pins'])
    if oom_count() != initial_oom:
        raise RuntimeError('New kernel OOM; stopping without retry')
    artifact_names = ('DMap_example.cpp', 'DMap_example.cpp.o', 'example', 'snapshot_only.patch',
                      'DMap_example.original.cpp', 'weighted_validation.json', 'weighted_flags.make',
                      'weighted_link.txt', 'build_commands.json', 'build_commands.sh',
                      'input_sha256.json', 'linked_libraries.txt', 'build.log')
    artifact_hashes = {name: sha256(output / name) for name in artifact_names}
    (output / 'binary_sha256.txt').write_text('{}  {}\n{}  {}\n'.format(
        artifact_hashes['example'], executable, inputs['pins'][core_library], core_library))
    report = {
        'status': 'built_not_launched',
        'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'implementation': 'ray_length_weighted_free_evidence',
        'change': 'Only ExperimentSnapshotCallback publishes native occupied centers directly; '
                  'mapping, unknown-octree updates, timestamps, frame and topic are unchanged',
        'weighted_build': str(weighted_build),
        'weighted_validation': str(inputs['validation_path']),
        'weighted_validation_sha256': inputs['pins'][inputs['validation_path']],
        'source': str(source), 'source_sha256': artifact_hashes['DMap_example.cpp'],
        'object': str(obj), 'object_sha256': artifact_hashes['DMap_example.cpp.o'],
        'executable': str(executable), 'executable_sha256': artifact_hashes['example'],
        'core_library': str(core_library), 'core_library_sha256': inputs['pins'][core_library],
        'reference_source': str(inputs['reference_source']),
        'reference_source_sha256': inputs['pins'][inputs['reference_source']],
        'callback_only_source_matches_reference': True,
        'patch': str(patch), 'patch_sha256': artifact_hashes['snapshot_only.patch'],
        'original_flags': str(inputs['flags_path']),
        'original_flags_sha256': inputs['pins'][inputs['flags_path']],
        'original_link_command': str(inputs['link_path']),
        'original_link_command_sha256': inputs['pins'][inputs['link_path']],
        'commands': str(commands_path), 'commands_sha256': artifact_hashes['build_commands.json'],
        'build_script_sha256': inputs['pins'][Path(__file__).resolve()],
        'compiler_version': subprocess.check_output(['/usr/bin/c++', '--version'], text=True).splitlines()[0],
        'linked_libraries_sha256': artifact_hashes['linked_libraries.txt'],
        'historical_binaries_sha256': inputs['historical_pins'],
        'original_files_unchanged_after_build': True,
        'all_pinned_inputs_unchanged_after_build': True,
        'artifact_sha256': artifact_hashes,
        'oom_kill_before': initial_oom, 'oom_kill_after': oom_count(),
    }
    write_json(output / 'provenance.json', report)
    print(json.dumps({'executable': str(executable), 'sha256': artifact_hashes['example'],
                      'core_library': str(core_library),
                      'provenance': str(output / 'provenance.json')}, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weighted-build', required=True, type=repo_path,
                        help='Validated weighted build root (relative paths resolve from the repository)')
    parser.add_argument('--output', required=True, type=repo_path,
                        help='New directory for wrapper source, object, executable and provenance')
    args = parser.parse_args()
    build(args.weighted_build, args.output)


if __name__ == '__main__':
    main()
