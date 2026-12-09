"""Small helpers shared by sensor_monitor and teleop_key (no ROS node here)."""
import math
import time

from rclpy.time import Time


def closest_obstacle(scan, min_range=0.3):
    """(range m, angle rad in the laser frame) of the nearest valid return, or None.

    Returns shorter than min_range are the airframe (legs, props); NaN/inf and
    0 mean "no echo" on the LD19.
    """
    lo = max(min_range, scan.range_min)
    best = None
    for i, r in enumerate(scan.ranges):
        if math.isfinite(r) and lo <= r <= scan.range_max and (best is None or r < best[0]):
            best = (r, scan.angle_min + i * scan.angle_increment)
    return best


def valid_fraction(scan, min_range=0.3):
    lo = max(min_range, scan.range_min)
    n = len(scan.ranges)
    return sum(1 for r in scan.ranges if math.isfinite(r) and lo <= r <= scan.range_max) / n if n else 0.0


def direction(angle):
    """Angle (rad, CCW from forward, FLU) -> 'front' / 'left' / 'back' / 'right'."""
    deg = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
    if abs(deg) <= 45:
        return 'front'
    if 45 < deg <= 135:
        return 'left'
    if -135 <= deg < -45:
        return 'right'
    return 'back'


class LaserYaw:
    """Mount yaw of the scan frame in base_link, read once from the static TF.

    Scan angles are in the LiDAR frame; adding this yaw gives the direction
    relative to the nose. None until the TF has been received.
    """

    def __init__(self, tf_buffer, base_frame='base_link'):
        self.buffer, self.base = tf_buffer, base_frame
        self.frame = self.yaw = None

    def get(self, frame):
        if self.yaw is None or frame != self.frame:
            try:
                q = self.buffer.lookup_transform(self.base, frame, Time()).transform.rotation
            except Exception:
                return None
            self.frame = frame
            self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return self.yaw


class Rate:
    """Messages per second over a sliding window."""

    def __init__(self, window=2.0):
        self.window = window
        self.stamps = []

    def tick(self):
        now = time.monotonic()
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.pop(0)

    def hz(self):
        now = time.monotonic()
        recent = [t for t in self.stamps if now - t <= self.window]
        return len(recent) / self.window

    def age(self):
        return time.monotonic() - self.stamps[-1] if self.stamps else math.inf
