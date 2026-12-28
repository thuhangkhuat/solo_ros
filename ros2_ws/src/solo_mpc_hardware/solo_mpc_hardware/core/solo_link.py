"""3DR Solo through solo_bridge: EKF fix -> world state, MPC plan -> velocity command.

The Solo's text relay reports the EKF's global position, ENU velocity and compass
heading, and accepts only velocity commands (no yaw, no position setpoints).
`world` is the controller's map frame: its origin is placed so the vehicle's
latched start position equals the scenario start, rotated by `field_yaw` (angle
of world +x counter-clockwise from east). No ROS imports; see solo_link_node.
"""

import math

import numpy as np

from .dynamics import velocity_commanded, velocity_loop_model
from .references import sample_trajectory

# WGS-84
_A = 6378137.0
_E2 = 6.69437999014e-3


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class LocalFrame:
    """Flat-earth ENU tangent plane around a latched fix, mapped into `world`."""

    def __init__(self, lat0, lon0, world_start, field_yaw=0.0):
        self.lat0, self.lon0, self.field_yaw = float(lat0), float(lon0), float(field_yaw)
        self.world_start = np.asarray(world_start, float)[:2]
        lat = math.radians(self.lat0)
        w = math.sqrt(1 - _E2 * math.sin(lat) ** 2)
        self.north_per_rad = _A * (1 - _E2) / w ** 3            # meridian radius
        self.east_per_rad = _A / w * math.cos(lat)              # parallel radius
        self.to_world_rotation = rotation(-self.field_yaw)

    def enu(self, lat, lon):
        return np.array([math.radians(lon - self.lon0) * self.east_per_rad,
                         math.radians(lat - self.lat0) * self.north_per_rad])

    def position(self, lat, lon):
        return self.world_start + self.to_world_rotation @ self.enu(lat, lon)

    def vector_to_world(self, enu_xy):
        return self.to_world_rotation @ np.asarray(enu_xy, float)[:2]

    def vector_to_enu(self, world_xy):
        return rotation(self.field_yaw) @ np.asarray(world_xy, float)[:2]

    def yaw(self, heading_deg):
        """Compass heading (deg clockwise from north) -> world yaw (rad, CCW from world +x)."""
        yaw = math.pi / 2 - math.radians(heading_deg) - self.field_yaw
        return math.atan2(math.sin(yaw), math.cos(yaw))


def takeoff_field_yaw(headings_deg):
    """field_yaw putting world +y along the mean (circular) heading: the nose at takeoff.

    The camera's square footprint turns with the nose and the relay cannot
    command yaw, so aligning world axes with the parked heading keeps it
    aligned with the controller's world-axis viewing box.
    """
    angles = np.radians(np.asarray(headings_deg, float))
    heading = math.atan2(np.sin(angles).mean(), np.cos(angles).mean())
    return -heading


def yaw_quaternion(yaw):
    """Level attitude: the relay reports no roll or pitch."""
    return np.array([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])


class OriginLatch:
    """Mean of the first `samples` fixes on the ground; fixed once complete."""

    def __init__(self, samples):
        self.samples = max(1, int(samples))
        self.fixes = []

    @property
    def ready(self):
        return len(self.fixes) >= self.samples

    def add(self, lat, lon):
        if not self.ready and math.isfinite(lat) and math.isfinite(lon):
            self.fixes.append((lat, lon))
        return self.ready

    def origin(self):
        return tuple(np.mean(self.fixes, axis=0)) if self.ready else None

    def reset(self):
        self.fixes = []


def altitude_rate(z, settings, target=None):
    """Climb rate towards target (default flight_altitude), clipped to vertical_speed_limit."""
    target = settings["flight_altitude"] if target is None else target
    return float(np.clip(settings["altitude_kp"] * (target - z),
                         -settings["vertical_speed_limit"], settings["vertical_speed_limit"]))


def velocity_command(points, elapsed, position, settings, cfg, link, hold_altitude=None):
    """World velocity [vx, vy, vz] and the reason; anything but "tracking" is a hover.

    The plan is sampled at its own time; the velocity feed-forward is corrected
    towards the planned position, since the relay has no position setpoints.
    Altitude is held in every case: at hold_altitude if given (the altitude at
    enable, see solo_link enable_altitude_range), else at flight_altitude.
    """
    hover = np.array([0.0, 0.0, altitude_rate(position[2], settings, hold_altitude)])
    if points is None or not 0 <= elapsed <= settings["command_timeout_sim"]:
        return hover, "expired_command"
    # command_lead: sample the plan this far ahead. The FCU velocity loop lags its
    # setpoint by ~0.3 s; commanding the plan's present velocity left the Solo
    # faster than planned while braking, every replan started from that surplus and
    # the stop point crept past the goal (2026-12-14 setpoint flight: 1-2 m
    # overshoot and a limit cycle around a static goal).
    # The lead never runs past the plan's end, nor hides a plan that is itself too old.
    at = elapsed + link.get("command_lead", 0.0)
    if points:
        last = points[-1].time_from_start
        at = min(at, max(elapsed, last.sec + last.nanosec * 1e-9))
    try:
        _, vxy, _ = sample_trajectory(points, at)
        if velocity_commanded(cfg):
            # The control is the setpoint itself: the plan already contains the
            # velocity loop's lag and overshoot, so command_lead does not apply.
            _, _, vxy = sample_trajectory(points, elapsed)
        # The position error is taken against the plan *now*: against the plan at
        # `at` it is ~lead * v ahead of a moving Solo, and tracking_kp turned that
        # into extra speed along the motion (positive feedback; with the Solo's
        # ~30% overshoot the sim kept 0.6 m/s away from a lost target for 6 s).
        xy, _, _ = sample_trajectory(points, elapsed)
    except ValueError:
        return hover, "invalid_command"
    xmin, ymin, xmax, ymax = cfg["WORLD_BOUNDS"]
    margin = link["geofence_margin"]
    if not (xmin - margin <= position[0] <= xmax + margin and ymin - margin <= position[1] <= ymax + margin):
        return hover, "outside_geofence"
    error = xy - position[:2]
    if np.linalg.norm(error) > link["max_tracking_error"]:
        return hover, "tracking_error"
    velocity = vxy + link["tracking_kp"] * error
    limit = cfg["VMAX"] + link["command_speed_margin"]
    speed = np.linalg.norm(velocity)
    if speed > limit:
        velocity *= limit / speed
    return np.array([*velocity, hover[2]]), "tracking"


def predict_state(position, velocity, age, commands, now, command_delay, tau, step=0.02):
    """Carry a delayed measurement forward to `now` with the velocity commands sent since.

    position, velocity: world xy measured `age` s ago (GPS/EKF latency). commands:
    [(time, world vxy)] in ascending time on the same clock as `now`. The FCU is
    modelled as following each command `command_delay` s after it was sent, with a
    first-order lag `tau`; before the first recorded command the velocity is held.
    Returns the predicted (xy, vxy). age <= 0 or tau <= 0 returns the input unchanged.
    """
    p = np.asarray(position, float)[:2].copy()
    v = np.asarray(velocity, float)[:2].copy()
    if age <= 0 or tau <= 0:
        return p, v
    times = [c[0] for c in commands]
    t = now - age
    while t < now - 1e-9:
        h = min(step, now - t)
        i = int(np.searchsorted(times, t - command_delay, side="right")) - 1
        if i >= 0:
            v = v + (np.asarray(commands[i][1], float)[:2] - v) * min(h / tau, 1.0)
        p = p + v * h
        t += h
    return p, v


class VelocityLoopObserver:
    """Position, velocity and acceleration now, from delayed measurements and the commands sent.

    The velocity loop model (core/dynamics.py, FCU_WN / FCU_ZETA) is run at the measurement's
    own time, `delay` s behind, and corrected with each measured velocity: differencing 5 Hz
    velocities gives the acceleration late and noisy, and the model needs it. The corrected
    state is then carried to `now` with the commands sent since.
    """

    def __init__(self, wn, zeta, delay=0.0, velocity_gain=0.6, accel_gain=1.0, step=0.02):
        self.wn, self.zeta, self.delay, self.step = float(wn), float(zeta), float(delay), float(step)
        self.velocity_gain, self.accel_gain = velocity_gain, accel_gain
        self.at = self.v = self.a = None

    def _run(self, p, v, a, start, end, commands):
        times = [c[0] for c in commands]
        t = start
        while t < end - 1e-9:
            h = min(self.step, end - t)
            i = int(np.searchsorted(times, t, side="right")) - 1
            # No command on record: assume the loop is settled at this velocity.
            u = np.asarray(commands[i][1], float)[:2] if i >= 0 else v
            Ad, Bd = velocity_loop_model(h, self.wn, self.zeta)
            p, v, a = Ad @ np.array([p, v, a]) + Bd @ u[None]
            t += h
        return p, v, a

    def update(self, position, velocity, now, commands):
        """commands: [(time, world vxy)], ascending, same clock as now. Returns (p, v, a) at now."""
        p, z = np.asarray(position, float)[:2], np.asarray(velocity, float)[:2]
        at = now - self.delay
        if self.at is None or not 0 < at - self.at <= 1.0:
            self.v, self.a = z.copy(), np.zeros(2)
        else:
            _, v, a = self._run(p, self.v, self.a, self.at, at, commands)
            self.v = v + self.velocity_gain * (z - v)
            self.a = a + self.accel_gain * (z - v)
        self.at = at
        return self._run(p, self.v, self.a, at, now, commands)
