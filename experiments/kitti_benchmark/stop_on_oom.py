#!/usr/bin/env python3
"""Run one command once, stopping its process group on a new kernel OOM kill."""
import argparse
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def oom_count():
    for line in Path('/proc/vmstat').read_text().splitlines():
        key, value = line.split()
        if key == 'oom_kill':
            return int(value)
    raise RuntimeError('Kernel OOM counter unavailable')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', required=True, type=Path)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command or args.report.exists():
        raise ValueError('Expected a command and a new report path')
    initial = oom_count()
    child = subprocess.Popen(command, start_new_session=True)
    while True:
        current = oom_count()
        if current > initial:
            print('OOM detected: immediately stopping the entire experiment process group. No retry.', flush=True)
            # Interrupt the runner itself immediately, including between variants,
            # as well as its current feeder/mapper/exporter. Existing shell EXIT
            # traps shut down the dedicated ROS master during the grace period.
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            kernel = subprocess.run(['dmesg', '--ctime'], stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True)
            report = {'state': 'stopped_on_oom', 'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                      'oom_kill_before': initial, 'oom_kill_after': current,
                      'command': command, 'runner_returncode': child.returncode,
                      'retry_performed': False, 'kernel_log_tail': kernel.stdout.splitlines()[-15:]}
            args.report.parent.mkdir(parents=True, exist_ok=True)
            args.report.write_text(json.dumps(report, indent=2) + '\n')
            return 137
        result = child.poll()
        if result is not None:
            return result
        time.sleep(0.25)


if __name__ == '__main__':
    sys.exit(main())
