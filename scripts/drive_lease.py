"""Short Pi-issued leases prevent buffered network commands from looking fresh."""
import math
import secrets


class DriveLease:
    def __init__(self, linear=0.15, angular=1.0, lifetime=0.8, timeout=0.3):
        self.linear, self.angular = linear, angular
        self.lifetime, self.timeout = lifetime, timeout
        self.tokens = {}
        self.owner = None
        self.armed = False
        self.target = (0.0, 0.0)
        self.last = -math.inf
        self.active_token = ''

    def issue(self, now):
        self.tokens = {key: end for key, end in self.tokens.items() if end > now}
        token = secrets.token_hex(12)
        self.tokens[token] = now + self.lifetime
        return token

    def trip(self):
        self.armed = False
        self.owner = None
        self.target = (0.0, 0.0)
        self.active_token = ''

    def receive(self, data, now, healthy):
        self.tick(now, healthy)
        try:
            token, client = data['lease'], data['client']
            lin, ang, held = data['linear'], data['angular'], data['held']
            valid = (isinstance(token, str) and self.tokens.get(token, -math.inf) > now
                and isinstance(client, str) and 1 <= len(client) <= 64
                and isinstance(held, bool)
                and all(isinstance(v, (float, int)) and not isinstance(v, bool)
                        and math.isfinite(v) for v in (lin, ang)))
            if not valid or not healthy: raise ValueError()
            if not held:
                if lin != 0 or ang != 0: raise ValueError()
                self.armed, self.owner = True, client
            elif not self.armed or self.owner != client:
                raise ValueError()
            # System.Text.Json writes a double zero as JSON 0. json.loads then
            # yields an int, but ROS float64 serialization requires a float.
            self.target = (float(max(-self.linear, min(self.linear, lin))),
                           float(max(-self.angular, min(self.angular, ang))))
            self.last, self.active_token = now, token
        except (ValueError, TypeError, KeyError):
            self.trip()

    def tick(self, now, healthy):
        if (not healthy or now-self.last > self.timeout or
                self.tokens.get(self.active_token, -math.inf) <= now):
            self.trip()
        return self.target
