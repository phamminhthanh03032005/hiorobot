"""Pure-Python command guard, shared by CircuitPython firmware and host tests."""
import math


class MotorGuard:
    def __init__(self, timeout=0.35, limit=6.0):
        self.timeout = timeout
        self.limit = limit
        self.armed = False
        self.target = [0.0] * 4
        self.last = -1e9
        self.reason = 'boot'
        self.line = bytearray()

    def trip(self, reason):
        self.armed = False
        self.target = [0.0] * 4
        self.reason = reason

    def accept(self, line, now):
        try:
            parts = line.strip().split(',')
            if len(parts) != 5 or parts[0] != 'CMD': raise ValueError()
            values = [float(value) for value in parts[1:]]
            if not all(math.isfinite(v) and abs(v) <= self.limit for v in values):
                raise ValueError()
        except (ValueError, TypeError):
            self.trip('invalid_command')
            return
        zero = all(v == 0 for v in values)
        # After boot or a fault, queued nonzero commands cannot restart a motor.
        if zero:
            self.armed = True
            self.reason = ''
        if self.armed:
            self.target = values
            self.last = now

    def receive(self, chunk, now):
        for byte in chunk:
            if byte == 10:
                if self.line:
                    try: self.accept(self.line.decode('ascii'), now)
                    except UnicodeError: self.trip('invalid_command')
                self.line = bytearray()
            elif len(self.line) < 96:
                self.line.append(byte)
            else:
                self.line = bytearray()
                self.trip('rx_overflow')

    def check(self, now, connected):
        if not connected:
            self.line = bytearray()
            self.trip('usb_disconnected')
        elif self.armed and now - self.last > self.timeout:
            self.trip('command_timeout')
        return self.target


class TelemetryWriter:
    """One bounded pending frame; serial.write must use write_timeout=0."""
    def __init__(self, timeout=0.2):
        self.pending = b''
        self.started = 0.0
        self.timeout = timeout

    def queue(self, payload, now):
        if not self.pending:
            self.pending = payload
            self.started = now

    def service(self, serial, now):
        if not self.pending: return True
        if now - self.started > self.timeout:
            # Resynchronise a partial JSON line when the host starts reading again.
            self.pending = b'\n'
            self.started = now
            return False
        written = serial.write(self.pending) or 0
        self.pending = self.pending[written:]
        return True
