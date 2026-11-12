#!/usr/bin/env python3
"""Run the Pi launch independently of SSH; keep logs and stop only our process group.

No automatic restart after base/USB failure. Actual motor stopping also depends
on the Motion firmware and must be verified on the raised-wheel test stand.
This does not survive a Pi reboot or loss of power.
"""
import argparse
from collections import deque
from contextlib import contextmanager
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def identity(pid):
    try:
        data = Path(f'/proc/{pid}/stat').read_text().rpartition(') ')[2].split()
        if data[0] == 'Z': return None
        return data[19]  # Linux /proc stat field 22: process start time.
    except (OSError, IndexError):
        return None


class RobotSession:
    def __init__(self, workspace):
        self.workspace = Path(workspace).expanduser().resolve()
        self.runner = self.workspace / 'src/hiorobot/scripts/run_robot.sh'
        self.directory = self.workspace / 'log/robot_sessions'
        self.directory.mkdir(parents=True, exist_ok=True)
        self.record_path = self.directory / 'session.json'
        self.boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()

    @contextmanager
    def lock(self):
        with (self.directory / 'session.lock').open('a') as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            yield

    def record(self):
        if not self.record_path.exists(): return None
        try:
            return json.loads(self.record_path.read_text())
        except (OSError, ValueError) as exc:
            raise RuntimeError(f'Khong doc duoc {self.record_path}: {exc}') from exc

    def alive(self, record):
        if not record or record.get('boot') != self.boot: return False
        pid = record.get('pid')
        if not isinstance(pid, int) or pid <= 1 or pid == os.getpid(): return False
        if identity(pid) != record.get('start'): return False
        try: return os.getpgid(pid) == pid
        except ProcessLookupError: return False

    def start(self):
        with self.lock():
            record = self.record()
            if self.alive(record): return record, False
            if not self.runner.is_file(): raise RuntimeError(f'Khong thay {self.runner}')
            log = self.directory / datetime.now().strftime('robot_%Y%m%d_%H%M%S_%f.log')
            with log.open('wb') as stream:
                child = subprocess.Popen(['bash', str(self.runner)], cwd=str(self.workspace),
                    stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                    start_new_session=True, close_fds=True)
            record = dict(pid=child.pid, start=identity(child.pid), boot=self.boot,
                          log=str(log), started=datetime.now().isoformat(timespec='seconds'))
            temp = self.record_path.with_suffix('.tmp')
            temp.write_text(json.dumps(record, indent=2))
            temp.replace(self.record_path)
            time.sleep(0.8)
            if child.poll() is not None:
                raise RuntimeError(f'Launch da dung (exit {child.returncode}). Log: {log}\n'+self.logs(25))
            return record, True

    def stop(self):
        with self.lock():
            record = self.record()
            if not self.alive(record): return False
            for sig, seconds in ((signal.SIGINT, 15), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
                if not self.alive(record): return True
                try: os.killpg(record['pid'], sig)
                except ProcessLookupError: return True
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    if not self.alive(record): return True
                    time.sleep(0.1)
            raise RuntimeError('Chua xac nhan launch da dung; xem log va trang thai USB.')

    def logs(self, lines):
        record = self.record()
        if not record: return 'Chua co phien robot duoc luu.'
        path = Path(record['log'])
        if not path.is_file(): return f'Khong thay log: {path}'
        with path.open(errors='replace') as stream:
            return ''.join(deque(stream, maxlen=lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('start', 'stop', 'status', 'logs'))
    parser.add_argument('--workspace', default=str(Path.home() / 'hiorobot_ws'))
    parser.add_argument('--tail', type=int, default=40)
    args = parser.parse_args()
    session = RobotSession(args.workspace)
    try:
        if args.action == 'start':
            record, started = session.start()
            print(('Da mo' if started else 'Dang chay, khong mo trung') + f" launch PID={record['pid']}")
            print('Chuong trinh chay doc lap SSH. Thu dung tren gia ke truoc; xem README.md.')
            print('Log: ' + record['log'])
            print('Dung xe/ROS: python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py stop')
        elif args.action == 'stop':
            print('Da dung phien robot.' if session.stop() else 'Khong co phien robot dang chay do script quan ly.')
        elif args.action == 'status':
            record = session.record()
            print('RUNNING' if session.alive(record) else 'STOPPED')
            if record and record.get('boot') != session.boot:
                print('PI_REBOOTED_SINCE_START: Pi da khoi dong lai sau phien da luu.')
            if record: print(json.dumps(record, indent=2))
        else:
            if args.tail < 1: raise ValueError('--tail must be >= 1')
            print(session.logs(args.tail))
    except (OSError, ValueError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__': sys.exit(main())
