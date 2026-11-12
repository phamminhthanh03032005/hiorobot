#!/usr/bin/env python3
"""Read actual Motion safety metadata; sends ZERO commands only, never movement.

Disconnect motors OR secure all four wheels clear of the floor, with an
accessible power disconnect, before powering the board for this check.
Close ROS/miniterm first. Metadata is not an electrical watchdog validation.
"""
import argparse
import json
import math
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/'
        'usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00')
    parser.add_argument('--min-wheel-limit',type=float,default=12.0)
    args = parser.parse_args()
    print('CHI KIEM TRA FIRMWARE. Cach ly motor HOAC ke chac ca 4 banh roi san. Khong gui lenh chay.')
    zero = b'CMD,0,0,0,0\n'
    with serial.Serial(args.port, 115200, timeout=.05, write_timeout=.2) as port:
        line = bytearray()
        deadline, last_zero, good = time.monotonic()+15., 0., 0
        try:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now-last_zero >= .1:
                    port.write(zero)
                    last_zero = now
                for byte in port.read(min(port.in_waiting or 1, 4096)):
                    if byte != 10:
                        if len(line) < 4096: line.append(byte)
                        else: line.clear()
                        continue
                    try: packet = json.loads(line)
                    except (ValueError, UnicodeError): packet = None
                    line.clear()
                    if not isinstance(packet, dict) or 'p' not in packet: continue
                    if (packet.get('safety_version') != 2 or
                            packet.get('hw_watchdog') is not True):
                        raise RuntimeError('Firmware cu/thieu watchdog. Khong khoi dong ROS.')
                    limit=packet.get('wheel_speed_limit',0.)
                    if (not isinstance(limit,(int,float)) or isinstance(limit,bool) or
                            not math.isfinite(limit) or limit<args.min_wheel_limit):
                        raise RuntimeError('Firmware chua co gioi han toc do v4. Can cap nhat Motion cung Pi.')
                    if packet.get('cmd_armed') is True:
                        good += 1
                        if good >= 3:
                            print(f'PASS metadata: safety_version=2, hw_watchdog=true, cmd_armed=true, wheel_speed_limit={limit}')
                            print('Moi xac nhan JSON; CHUA kiem chung dung tren motor that.')
                            return
            raise RuntimeError('Khong nhan du JSON firmware v2. Chua thu quay banh; gui log de kiem tra.')
        finally:
            try: port.write(zero)
            except serial.SerialException: pass


if __name__ == '__main__':
    main()
