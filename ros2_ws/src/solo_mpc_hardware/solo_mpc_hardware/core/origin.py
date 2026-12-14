"""Shared XY origin protocol. All times in status messages use synchronized Unix clocks."""
import math
from uuid import uuid4

from .solo_link import OriginLatch


def number(x):
    return type(x) is int or (type(x) is float and math.isfinite(x))


def valid_fix(lat, lon):
    return number(lat) and number(lon) and -90 < lat < 90 and -180 <= lon <= 180


class OriginConfig:
    def __init__(self, names, field, link):
        if not names or len(set(names)) != len(names):
            raise ValueError("expected unique fleet names")
        self.names = list(names)
        self.mode = field.get("origin_mode", "from_uav")
        self.source = field.get("origin_uav", "uav1")
        self.yaw = field.get("field_yaw_deg", link.get("field_yaw_deg", 0.0))
        self.samples = link.get("origin_samples", 200)
        if not number(self.yaw) or abs(self.yaw) > 360:
            raise ValueError("field_yaw_deg must be numeric in [-360, 360]")
        if type(self.samples) is not int or self.samples < 1:
            raise ValueError("origin_samples must be a positive integer")
        self.fixed = None
        if self.mode == "fixed":
            self.fixed = (field.get("origin_lat"), field.get("origin_lon"))
            if not valid_fix(*self.fixed):
                raise ValueError("fixed requires valid origin_lat and origin_lon")
            self.source = None
        elif self.mode != "from_uav" or self.source not in names:
            raise ValueError("expected fixed or from_uav with origin_uav in fleet")

    def accepts(self, msg, name, boot):
        if not isinstance(msg, dict):
            return False
        xy = (msg.get("origin_lat"), msg.get("origin_lon"))
        members = msg.get("members")
        return (valid_fix(*xy) and (self.fixed is None or self.fixed == xy)
                and msg.get("origin_mode") == self.mode and msg.get("origin_uav") == self.source
                and number(msg.get("field_yaw_deg")) and msg["field_yaw_deg"] == self.yaw
                and isinstance(members, dict) and set(members) == set(self.names)
                and members.get(name) == boot and isinstance(msg.get("id"), str)
                and bool(msg["id"]) and type(msg.get("ready")) is bool)


class OriginCoordinator:
    """One immutable origin per set of link processes. Reset only by restarting the session."""
    def __init__(self, config, timeout):
        self.config = config
        if not number(timeout) or timeout <= 0:
            raise ValueError("link_timeout_wall must be positive")
        self.timeout = timeout
        self.status = {}
        self.latch = OriginLatch(config.samples)
        self.last_stamp = None
        self.origin = None

    def all_disarmed(self, now):
        return (set(self.status) == set(self.config.names)
                and len({s["vehicle"] for s in self.status.values()}) == len(self.config.names)
                and all(abs(s["fix_stamp"] - now) <= self.timeout for s in self.status.values()))

    def pending(self, now):
        if not self.origin or not self.all_disarmed(now):
            return False
        return (all(s["boot"] == self.origin["members"][n] for n, s in self.status.items())
                and not all(s.get("origin_ready") is True for s in self.status.values()))

    def update(self, name, data, now):
        c = self.config
        old = self.status.get(name)
        if (not isinstance(data, dict) or data.get("disarmed") is not True
                or not number(data.get("fix_stamp")) or not 0 < data["fix_stamp"] < 1e12
                or not valid_fix(data.get("lat"), data.get("lon"))
                or not isinstance(data.get("boot"), str) or not data["boot"]
                or not isinstance(data.get("vehicle"), str) or not data["vehicle"]):
            self.status.pop(name, None)
            self.latch.reset()
            return None
        if old and (old["boot"] != data["boot"] or old["fix_stamp"] < now - self.timeout):
            self.latch.reset()
        self.status[name] = data
        if self.origin and self.origin["ready"]:
            return None
        if not self.all_disarmed(now):
            self.latch.reset()
            return None
        members = {n: s["boot"] for n, s in self.status.items()}
        if self.origin:
            if members == self.origin["members"] and all(
                    s.get("origin_id") == self.origin["id"] for s in self.status.values()):
                self.origin = dict(self.origin, ready=True)
                return self.origin
            return None
        if any(s.get("origin_id") for s in self.status.values()):
            return None
        if c.fixed is None:
            if name != c.source or (self.last_stamp is not None and data["fix_stamp"] <= self.last_stamp):
                return None
            self.last_stamp = data["fix_stamp"]
            if not self.latch.add(data["lat"], data["lon"]):
                return None
        lat, lon = c.fixed or self.latch.origin()
        self.origin = dict(id=uuid4().hex, members=members, origin_mode=c.mode, origin_uav=c.source,
                           origin_lat=float(lat), origin_lon=float(lon), field_yaw_deg=c.yaw, ready=False)
        return self.origin
