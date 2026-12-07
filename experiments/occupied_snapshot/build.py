#!/usr/bin/env python3
"""Build an isolated occupied-only snapshot wrapper; never launch the mapper."""
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = REPO / 'dmap_dynamic_ws/src/D-Map/src/DMap_example.cpp'
ORIGINAL_EXE = REPO / 'dmap_dynamic_ws/devel/lib/dmap/example'
CORE_LIBRARY = REPO / 'dmap_dynamic_ws/devel/lib/libdmap_lib.so'
BUILD = REPO / 'dmap_dynamic_ws/build/D-Map'
EXPECTED = {
    SOURCE: '4fd9d8ba777495227bdd575bc24eaa73f750f6b55a6ef17f9d08973b589ea3e4',
    ORIGINAL_EXE: 'e87e9b8d12bc7e5cd5dff5a841b942048eabc7527275c120a84c4d06826e44bd',
    CORE_LIBRARY: '3a8655216806c428d3b92a0b191d872ceadfe94c668d9cbe9188cae66b2f20fe',
}


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for data in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            digest.update(data)
    return digest.hexdigest()


def oom_count():
    for line in Path('/proc/vmstat').read_text().splitlines():
        key, value = line.split()
        if key == 'oom_kill':
            return int(value)
    raise RuntimeError('Kernel OOM counter unavailable')


def main():
    source = HERE / 'DMap_example.cpp'
    obj = HERE / 'DMap_example.cpp.o'
    executable = HERE / 'example'
    for path in (source, obj, executable, HERE / 'provenance.json'):
        if path.exists():
            raise FileExistsError('Refusing to overwrite {}'.format(path))
    for path, digest in EXPECTED.items():
        if sha256(path) != digest:
            raise ValueError('Original source/binary changed: {}'.format(path))

    original = SOURCE.read_text()
    old = '''void ExperimentSnapshotCallback(const std_msgs::EmptyConstPtr &) {
\tVisualization();
}'''
    new = '''void ExperimentSnapshotCallback(const std_msgs::EmptyConstPtr &) {
\tconst ros::Time output_stamp = SYNC_MAP_STAMP_EN ? last_updated : ros::Time::now();
\tPointClouds occupied_vis;
\tdmap_->occupied_pointcloud_visualize(occupied_vis.points);
\tsensor_msgs::PointCloud2 output_occupied;
\tpcl::toROSMsg(occupied_vis, output_occupied);
\toutput_occupied.header.stamp = output_stamp;
\toutput_occupied.header.frame_id = fixed_frame.c_str();
\tdmap_gridmap_pub.publish(output_occupied);
}'''
    if original.count(old) != 1:
        raise ValueError('Expected exactly one unchanged snapshot callback')
    modified = original.replace(old, new, 1)
    (HERE / 'DMap_example.original.cpp').write_text(original)
    source.write_text(modified)
    (HERE / 'snapshot_only.patch').write_text(''.join(difflib.unified_diff(
        original.splitlines(keepends=True), modified.splitlines(keepends=True),
        fromfile=str(SOURCE), tofile=str(source))))

    flags_path = BUILD / 'CMakeFiles/example.dir/flags.make'
    link_path = BUILD / 'CMakeFiles/example.dir/link.txt'
    flags_text, link_text = flags_path.read_text(), link_path.read_text()
    (HERE / 'original_flags.make').write_text(flags_text)
    (HERE / 'original_link.txt').write_text(link_text)
    flags = {}
    for line in flags_text.splitlines():
        if ' = ' in line:
            key, value = line.split(' = ', 1)
            flags[key] = shlex.split(value)
    compile_command = ['/usr/bin/c++'] + flags['CXX_DEFINES'] + flags['CXX_INCLUDES'] + flags['CXX_FLAGS']
    compile_command += ['-o', str(obj), '-c', str(source)]
    link_command = shlex.split(link_text)
    old_object = 'CMakeFiles/example.dir/src/DMap_example.cpp.o'
    if link_command.count(old_object) != 1 or link_command.count(str(ORIGINAL_EXE)) != 1:
        raise ValueError('Unexpected original link command')
    link_command[link_command.index(old_object)] = str(obj)
    link_command[link_command.index(str(ORIGINAL_EXE))] = str(executable)
    if str(CORE_LIBRARY) not in link_command:
        raise ValueError('Link command does not use the pinned core library')
    commands = [compile_command, link_command]
    (HERE / 'build_commands.json').write_text(json.dumps(
        {'cwd': str(HERE), 'commands': commands}, indent=2) + '\n')
    shell_commands = ['#!/usr/bin/env bash', 'set -euo pipefail', 'cd -- ' + shlex.quote(str(HERE))]
    shell_commands += [shlex.join(command) for command in commands]
    (HERE / 'build_commands.sh').write_text('\n'.join(shell_commands) + '\n')
    (HERE / 'original_sha256.txt').write_text(''.join(
        '{}  {}\n'.format(digest, path) for path, digest in EXPECTED.items()))
    initial_oom = oom_count()
    with (HERE / 'build.log').open('w') as log:
        for command in commands:
            print('Compiling wrapper' if command is compile_command else 'Linking wrapper', flush=True)
            result = subprocess.run(command, cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
            if oom_count() != initial_oom:
                raise RuntimeError('New kernel OOM during build; stopping without retry')
            if result.returncode != 0:
                raise RuntimeError('Build command failed with code {}; see build.log'.format(result.returncode))
    for path, digest in EXPECTED.items():
        if sha256(path) != digest:
            raise ValueError('Original source/binary changed during build: {}'.format(path))
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = str(CORE_LIBRARY.parent) + (
        ':' + env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else '')
    linked = subprocess.check_output(['ldd', str(executable)], env=env, text=True)
    (HERE / 'linked_libraries.txt').write_text(linked)
    if 'libdmap_lib.so => ' + str(CORE_LIBRARY) not in linked:
        raise ValueError('Isolated wrapper resolves an unexpected core library')
    executable_hash = sha256(executable)
    (HERE / 'binary_sha256.txt').write_text('{}  {}\n{}  {}\n'.format(
        executable_hash, executable, EXPECTED[CORE_LIBRARY], CORE_LIBRARY))
    report = {
        'status': 'built_not_launched',
        'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'change': 'Only ExperimentSnapshotCallback changed: publish native occupied centers directly, preserving stamp/frame/topic; mapping and unknown octree updates unchanged',
        'original_files_sha256': {str(path): digest for path, digest in EXPECTED.items()},
        'original_files_unchanged_after_build': True,
        'source': str(source), 'source_sha256': sha256(source),
        'patch': str(HERE / 'snapshot_only.patch'), 'patch_sha256': sha256(HERE / 'snapshot_only.patch'),
        'executable': str(executable), 'executable_sha256': executable_hash,
        'core_library': str(CORE_LIBRARY), 'core_library_sha256': EXPECTED[CORE_LIBRARY],
        'original_flags': str(flags_path), 'original_flags_sha256': sha256(flags_path),
        'original_link_command': str(link_path), 'original_link_command_sha256': sha256(link_path),
        'commands': str(HERE / 'build_commands.json'), 'commands_sha256': sha256(HERE / 'build_commands.json'),
        'build_script_sha256': sha256(__file__),
        'compiler_version': subprocess.check_output(['/usr/bin/c++', '--version'], text=True).splitlines()[0],
        'linked_libraries_sha256': sha256(HERE / 'linked_libraries.txt'),
        'oom_kill_before': initial_oom, 'oom_kill_after': oom_count(),
    }
    (HERE / 'provenance.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'executable': str(executable), 'sha256': executable_hash,
                      'provenance': str(HERE / 'provenance.json')}, indent=2), flush=True)


if __name__ == '__main__':
    main()
