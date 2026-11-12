#!/usr/bin/env python3
"""Short, single-wheel PI test on the Pi; requires python3-serial.

Run while all four wheels are raised and code.py is running normally.
This talks to the existing CMD/JSON protocol; it does not modify firmware.
"""

import argparse
import fcntl
import json
import math
import statistics
import sys
import termios
import time

import serial


STOP = b'CMD,0.000,0.000,0.000,0.000\n'


class Feedback:
    def __init__(self):
        self.buffer = b''
        self.last_time = 0.0
        self.latest = None
        self.sequence = 0

    def read(self, port):
        chunk = port.read(min(max(port.in_waiting, 1), 4096))
        self.buffer += chunk
        if len(self.buffer) > 32768:
            raise RuntimeError('Serial data has no usable line boundaries.')
        packets = []
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            try:
                packet = json.loads(line)
                for key in ('p', 'v'):
                    values = packet[key]
                    if not isinstance(values, list) or len(values) != 4:
                        raise ValueError('Expected four wheels')
                    if not all(type(x) in (int, float) and math.isfinite(x)
                               for x in values):
                        raise ValueError('Invalid wheel feedback')
            except (ValueError, TypeError, KeyError):
                continue
            self.latest = packet
            self.last_time = time.monotonic()
            self.sequence += 1
            packets.append(packet)
        return packets


def send(port, values):
    payload = ('CMD,' + ','.join(f'{x:.3f}' for x in values) + '\n').encode()
    if port.write(payload) != len(payload):
        raise RuntimeError('Incomplete serial command write.')


def run(port, motor, speed, duration):
    feedback = Feedback()
    deadline = time.monotonic() + 8.0
    print('Waiting for firmware JSON (code.py must be running, not REPL)...', flush=True)
    while feedback.sequence < 3:
        feedback.read(port)
        if time.monotonic() > deadline:
            raise RuntimeError('No valid feedback. In miniterm: Ctrl+D, wait for JSON, then Ctrl+] to exit.')

    # Establish a stationary baseline before any nonzero command.
    start = time.monotonic()
    next_send = 0.0
    stopped = 0
    while time.monotonic() - start < 1.0 or stopped < 3:
        now = time.monotonic()
        if now - start > 4.0:
            raise RuntimeError('Wheels did not report a stationary baseline.')
        if now >= next_send:
            send(port, [0.0] * 4)
            next_send = now + 0.1
        for packet in feedback.read(port):
            stopped = stopped + 1 if max(map(abs, packet['v'])) < 0.15 else 0
        if time.monotonic() - feedback.last_time > 0.5:
            raise RuntimeError('Feedback lost before motion; test cancelled.')

    target = [0.0] * 4
    target[motor - 1] = speed
    initial_position = feedback.latest['p'][motor - 1]
    samples = []
    next_send = next_print = 0.0
    wrong_direction = wrong_wheel = 0
    start = time.monotonic()
    print(f'M{motor}: target={speed:.2f} rad/s ({speed * 60 / (2 * math.pi):.1f} RPM), duration={duration:.1f} s', flush=True)
    while time.monotonic() - start < duration:
        now = time.monotonic()
        if now - feedback.last_time > 0.5:
            raise RuntimeError('Feedback lost during motion; stopping.')
        if now >= next_send:
            send(port, target)
            next_send = now + 0.1
        for packet in feedback.read(port):
            velocity = packet['v'][motor - 1]
            if abs(velocity) > max(6.0, 2.5 * speed):
                raise RuntimeError('Unexpected wheel speed; stopping.')
            wrong_direction = wrong_direction + 1 if velocity < -0.5 else 0
            others = [abs(v) for i, v in enumerate(packet['v']) if i != motor - 1]
            wrong_wheel = wrong_wheel + 1 if max(others) > 0.5 else 0
            if wrong_direction >= 3 or wrong_wheel >= 3:
                raise RuntimeError('Wrong direction or another wheel moving; stopping.')
            if now - start >= duration / 2:
                samples.append(velocity)
        if now >= next_print:
            print(f"RUN v(rad/s)={feedback.latest['v']}", flush=True)
            next_print = now + 0.25

    # Keep sending stop commands and verify fresh, near-zero feedback.
    start = time.monotonic()
    next_send = 0.0
    stopped = 0
    while time.monotonic() - start < 1.0 or stopped < 3:
        now = time.monotonic()
        if now - start > 3.0:
            raise RuntimeError('STOP could not be verified from feedback.')
        if now >= next_send:
            send(port, [0.0] * 4)
            next_send = now + 0.1
        for packet in feedback.read(port):
            stopped = stopped + 1 if max(map(abs, packet['v'])) < 0.15 else 0
        if time.monotonic() - feedback.last_time > 0.5:
            raise RuntimeError('Feedback lost while checking STOP.')

    if not samples:
        raise RuntimeError('No speed samples in the second half of the test.')
    average = statistics.mean(samples)
    displacement = feedback.latest['p'][motor - 1] - initial_position
    print(f'TARGET={speed:.3f} rad/s; MEAN_LAST_HALF={average:.3f} rad/s; DELTA_P={displacement:.3f} rad', flush=True)
    print(f"STOP VERIFIED: v(rad/s)={feedback.latest['v']}", flush=True)
    if displacement <= 0.02 or average <= 0.1:
        raise RuntimeError('Little/no forward motion. Report the output before adjusting PI.')
    print('Communication/motion/stop test completed. Review tracking error before tuning PI.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--motor', type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument('--speed', type=float, default=2.0, help='Positive wheel speed in rad/s, maximum 3')
    parser.add_argument('--duration', type=float, default=3.0, help='Motion duration in seconds, 0.5 to 5')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0 < args.speed <= 3:
        parser.error('--speed must be positive and at most 3 rad/s')
    if not math.isfinite(args.duration) or not 0.5 <= args.duration <= 5:
        parser.error('--duration must be between 0.5 and 5 seconds')

    try:
        with serial.Serial(args.port, 115200, timeout=0.02,
                           write_timeout=0.2, exclusive=True) as port:
            fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            try:
                run(port, args.motor, args.speed, args.duration)
            finally:
                # Also runs after Ctrl+C, bad data, or a failed check.
                for _ in range(3):
                    try:
                        port.write(STOP)
                    except (OSError, serial.SerialException):
                        break
                    time.sleep(0.05)
    except KeyboardInterrupt:
        print('\nInterrupted; STOP commands attempted.', file=sys.stderr)
        return 130
    except (RuntimeError, OSError, serial.SerialException) as exc:
        print(f'TEST STOPPED: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
