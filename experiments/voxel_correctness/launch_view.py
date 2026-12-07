#!/usr/bin/env python3
"""Own one isolated ROS/RViz view; clean up its publishers when the window closes."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--port', type=int, default=11345)
    args = parser.parse_args()
    directory = args.directory.resolve()
    env = os.environ.copy()
    env.update({'ROS_MASTER_URI': 'http://127.0.0.1:{}'.format(args.port),
                'ROS_IP': '127.0.0.1', 'ROS_HOSTNAME': '127.0.0.1',
                'ROS_HOME': str(directory / 'ros_home'), 'ROS_LOG_DIR': str(directory / 'ros_logs'),
                'QT_QPA_PLATFORM': 'xcb', 'QT_X11_NO_MITSHM': '1',
                'OPENBLAS_NUM_THREADS': '1'})
    with socket.socket() as test:
        test.settimeout(1)
        if test.connect_ex(('127.0.0.1', args.port)) == 0:
            raise RuntimeError('Refusing to use occupied ROS master port')
    for path in ('ros_home', 'ros_logs'):
        (directory / path).mkdir(exist_ok=True)
    processes, handles = [], []
    status = {'state': 'starting', 'master_uri': env['ROS_MASTER_URI'], 'pids': {}}
    def save():
        (directory / 'viewer_status.json').write_text(json.dumps(status, indent=2) + '\n')
    def launch(name, command):
        handle = (directory / (name + '.log')).open('w')
        handles.append(handle)
        process = subprocess.Popen(command, env=env, stdout=handle, stderr=subprocess.STDOUT)
        processes.append(process)
        status['pids'][name] = process.pid
        save()
        return process
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    save()
    try:
        core = launch('roscore', ['roscore', '-p', str(args.port)])
        socket.setdefaulttimeout(2)
        master = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
        for _ in range(100):
            if core.poll() is not None:
                raise RuntimeError('ROS master exited; see roscore.log')
            try:
                if master.getPid('/voxel_view_launcher')[0] == 1:
                    break
            except (OSError, xmlrpc.client.Error):
                pass
            time.sleep(.2)
        else:
            raise TimeoutError('ROS master did not start')
        publisher = launch('publisher', [sys.executable, str(Path(__file__).with_name('publish_view.py')), str(directory)])
        rviz = launch('rviz', ['rviz', '-d', str(args.config.resolve()), '__name:=av2_voxel_correctness_rviz'])
        status['state'] = 'running'
        save()
        print('RViz launched with isolated master {}.'.format(env['ROS_MASTER_URI']), flush=True)
        while rviz.poll() is None:
            if publisher.poll() is not None or core.poll() is not None:
                raise RuntimeError('ROS publisher or master exited unexpectedly')
            time.sleep(.5)
        if rviz.returncode:
            raise RuntimeError('RViz exited with code {}'.format(rviz.returncode))
        status['state'] = 'closed'
    except BaseException as error:
        status['state'] = 'stopped'
        status['error'] = repr(error)
        raise
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in reversed(processes):
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for handle in handles:
            handle.close()
        save()


if __name__ == '__main__':
    main()
