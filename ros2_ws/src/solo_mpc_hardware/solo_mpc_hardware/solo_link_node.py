"""Adapter between solo_bridge (/<vehicle>/*) and the MPC controller for the real 3DR Solo.

State: /<vehicle>/global_position + rel_alt + heading_deg -> /<uav>/mpc/pose (world),
/<vehicle>/velocity -> /<uav>/mpc/velocity, /<vehicle>/mode + armed + link_ok ->
/<uav>/mavros/state (message type only; no MAVROS), TF world -> <vehicle>/base_link.
Command: /<uav>/mpc/trajectory -> /<vehicle>/cmd_vel (ENU velocity) at publish_rate,
only after [/<uav>]/mpc/enable or a scheduled swarm START while armed in GUIDED.

The fleet shares a frozen /swarm/origin agreed on the ground (disarmed). The
node never arms, changes mode or takes off; use the bridge services for that.
Like the simulation's setpoint node it never imports the optimizer.
"""

import json
import math
import os
import time
from uuid import uuid4
from pathlib import Path

import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory

from .core.origin import OriginConfig, valid_fix
from .core.mission import Mission
from .swarm_origin_node import ORIGIN_QOS
from .core.solo_link import LocalFrame, OriginLatch, takeoff_field_yaw, velocity_command, yaw_quaternion
from .fleet import mpc_prefix, select_uav
from .ros_utils import MISSION_QOS, pose_message, qos_profile_sensor_data, run_node, seconds

LINK_DEFAULTS = dict(
    vehicle=None,                # bridge namespace (/solo3/...); None = $SOLO_NAME, else solo3
    origin_samples=200,          # distinct source fixes (~20 s at 10 Hz)
    field_yaw_deg=0.0,           # world +x, degrees CCW from east
    tracking_kp=0.8,             # 1/s, planned-position correction on the velocity command
    max_tracking_error=1.5,      # m from the planned position -> hover
    command_speed_margin=0.1,    # m/s allowed above VMAX after correction
    geofence_margin=1.0,         # m outside the scenario bounds -> hover
    link_timeout_wall=1.5,       # s without a fix or link_ok -> link lost
    enable_altitude_tolerance=0.5,  # m from flight_altitude required to enable
    # [min, max] m: enable anywhere in this band and hold the altitude it was enabled at,
    # instead of flight_altitude +- tolerance (no altitude jump at hand-over). None: off.
    enable_altitude_range=None,
)


class SoloLink(Node):
    def __init__(self, args):
        self.swarm = len(args.names) > 1
        n = select_uav(args.names, args.uav)
        super().__init__(f"solo_link_{n}" if self.swarm else "solo_link")
        self.args = args
        self.name = n
        self.link = {**LINK_DEFAULTS, **args.settings_data.get("solo_link", {})}
        sv = (self.link["vehicle"] or os.environ.get("SOLO_NAME", "solo3")).strip("/")
        if self.swarm and not (self.link["vehicle"] or os.environ.get("SOLO_NAME")):
            raise ValueError("set SOLO_NAME to the physical bridge namespace on this Pi")
        self.vehicle_ns = sv
        self.boot = uuid4().hex
        self.origin_id = None
        self.origin_message = None
        self.origin_ready = False
        self.fix_data = {}
        self.armed_time = -math.inf
        self.legacy = self.link.get("single_takeoff_frame", False)
        if self.legacy and self.swarm:
            raise ValueError("single_takeoff_frame cannot be used in a swarm")
        self.origin_config = None if self.legacy else OriginConfig(args.names, args.scenario_data, self.link)
        self.latch = OriginLatch(self.link["origin_samples"])
        self.latch_headings = []
        self.frame = None
        self.rel_alt = self.heading = None      # (value, monotonic time)
        self.mode, self.armed = None, False
        self.link_ok = (False, -math.inf)
        self.last_fix = -math.inf
        self.position = None                    # (world xyz, stamp, monotonic time)
        self.trajectory = None
        self.mission = Mission()
        self.last_start = None
        self.battery = None
        self.mission_error = None
        self.enabled = False
        self.hold_altitude = None               # m, set at enable when enable_altitude_range is used
        self.last_reason = None
        self.log = (open(Path(args.run_dir, "solo_link.jsonl"), "a", buffering=1)
                    if args.run_dir else None)

        self.pose_pub = self.create_publisher(PoseStamped, f"/{n}/mpc/pose", qos_profile_sensor_data)
        self.velocity_pub = self.create_publisher(TwistStamped, f"/{n}/mpc/velocity", qos_profile_sensor_data)
        self.state_pub = self.create_publisher(State, f"/{n}/mavros/state", qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, f"/{sv}/cmd_vel", 10)
        prefix = mpc_prefix(args.names, n)
        self.status_pub = self.create_publisher(String, f"{prefix}/link_status", 10)
        if self.swarm:
            self.create_subscription(String, "/swarm/origin", self.on_origin, ORIGIN_QOS)
            self.create_subscription(String, "/swarm/mission_cmd", self.on_mission, MISSION_QOS)
            self.create_subscription(Float64, f"/{sv}/battery_voltage",
                                     lambda m: setattr(self, "battery", (m.data, time.monotonic())), 10)
            self.create_timer(0.01, self.start_if_due)
        self.tf = TransformBroadcaster(self)
        for typ, topic, cb in (
            (NavSatFix, f"/{sv}/global_position", self.on_fix),
            (Float64, f"/{sv}/rel_alt", lambda m: setattr(self, "rel_alt", (m.data, time.monotonic()))),
            (Float64, f"/{sv}/heading_deg", lambda m: setattr(self, "heading", (m.data, time.monotonic()))),
            (TwistStamped, f"/{sv}/velocity", self.on_velocity),
            (String, f"/{sv}/mode", lambda m: setattr(self, "mode", m.data)),
            (Bool, f"/{sv}/armed", self.on_armed),
            (Bool, f"/{sv}/link_ok", lambda m: setattr(self, "link_ok", (m.data, time.monotonic()))),
        ):
            self.create_subscription(typ, topic, cb, 10)
        self.create_subscription(JointTrajectory, f"/{n}/mpc/trajectory", self.on_trajectory,
                                 qos_profile_sensor_data)
        self.create_service(SetBool, f"{prefix}/enable", self.on_enable)
        self.create_service(Trigger, f"{prefix}/reset_origin", self.on_reset_origin)
        self.create_timer(0.1, self.publish_state)
        self.create_timer(1.0 / args.settings_data["publish_rate"], self.tick)
        self.get_logger().info(f"solo_link for {n} on /{sv}: waiting for DISARM and world origin")

    # ------------------------------------------------------------ state
    def fresh(self, item, timeout):
        return item is not None and time.monotonic() - item[-1] <= timeout

    def connected(self):
        timeout = self.link["link_timeout_wall"]
        return (self.link_ok[0] and self.fresh(self.link_ok, timeout)
                and time.monotonic() - self.last_fix <= timeout)

    def on_armed(self, msg):
        self.armed = msg.data
        self.armed_time = time.monotonic()
        if self.armed and self.frame is None:
            self.latch.reset()
            self.latch_headings.clear()

    def disarmed(self):
        return (not self.armed and self.connected()
                and time.monotonic() - self.armed_time <= self.link["link_timeout_wall"])

    def set_frame(self, lat, lon, yaw, origin_id, start=(0, 0)):
        self.frame = LocalFrame(lat, lon, start, math.radians(yaw))
        self.origin_id = origin_id
        self.record("origin", lat=lat, lon=lon, world_start=start[:2], origin_id=origin_id,
                    field_yaw_deg=yaw)
        self.get_logger().info(f"world origin latched: {origin_id} lat {lat:.7f} "
                               f"lon {lon:.7f} -> world {start[:2]}, yaw {yaw:.1f} deg")

    def on_origin(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not self.disarmed() or not self.origin_config.accepts(data, self.name, self.boot):
            return
        if self.frame is None and not data["ready"]:
            self.origin_message = data
            self.set_frame(data["origin_lat"], data["origin_lon"], data["field_yaw_deg"], data["id"])
        if data["ready"] and dict(data, ready=False) == self.origin_message:
            self.origin_ready = True

    def latch_single(self, msg):
        if not self.disarmed():
            self.latch.reset()
            self.latch_headings.clear()
            return
        if self.legacy:
            if not self.fresh(self.heading, self.args.settings_data["state_timeout_sim"]):
                return
            self.latch_headings.append(self.heading[0])
            if not self.latch.add(msg.latitude, msg.longitude):
                return
            self.set_frame(*self.latch.origin(), math.degrees(takeoff_field_yaw(self.latch_headings)),
                           self.boot, self.args.scenario_data["starts"][self.args.names.index(self.name)])
        else:
            c = self.origin_config
            if c.fixed is None and not self.latch.add(msg.latitude, msg.longitude):
                return
            self.set_frame(*(c.fixed or self.latch.origin()), c.yaw, self.boot)
        self.origin_ready = True

    def on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX or not valid_fix(msg.latitude, msg.longitude):
            self.last_fix = -math.inf
            self.latch.reset()
            self.latch_headings.clear()
            return
        stamp_sec = seconds(msg.header.stamp)
        if self.frame is None:
            if abs(time.time() - stamp_sec) > self.link["link_timeout_wall"]:
                return
            if stamp_sec <= self.fix_data.get("fix_stamp", -math.inf):
                return
            if not self.connected():
                self.latch.reset()
                self.latch_headings.clear()
        self.last_fix = time.monotonic()
        self.fix_data = dict(lat=msg.latitude, lon=msg.longitude, fix_stamp=stamp_sec)
        if self.frame is None:
            if not self.swarm:
                self.latch_single(msg)
            return
        timeout = self.args.settings_data["state_timeout_sim"]
        if not (self.fresh(self.rel_alt, timeout) and self.fresh(self.heading, timeout)):
            return                              # no pose without height and heading
        xy = self.frame.position(msg.latitude, msg.longitude)
        position = np.array([*xy, self.rel_alt[0]])
        yaw = self.frame.yaw(self.heading[0])
        stamp = msg.header.stamp
        self.position = (position, seconds(stamp), time.monotonic())
        self.pose_pub.publish(pose_message(position, stamp, yaw_quaternion(yaw)))
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "world", f"{self.vehicle_ns}/base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, position)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = map(float, yaw_quaternion(yaw))
        self.tf.sendTransform(t)

    def on_velocity(self, msg):
        if self.frame is None:
            return
        v = msg.twist.linear
        xy = self.frame.vector_to_world([v.x, v.y])
        out = TwistStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, "world"
        out.twist.linear.x, out.twist.linear.y, out.twist.linear.z = float(xy[0]), float(xy[1]), float(v.z)
        self.velocity_pub.publish(out)

    def publish_state(self):
        msg = State()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.connected = bool(self.connected() and self.origin_ready)
        msg.armed = bool(self.armed)
        msg.guided = self.mode == "GUIDED"
        msg.mode = self.mode or ""
        self.state_pub.publish(msg)

    # ---------------------------------------------------------- command
    def on_trajectory(self, msg):
        if msg.header.frame_id == "world" and list(msg.joint_names) == ["x", "y"]:
            self.trajectory = msg

    def trajectory_stamp(self):
        return None if self.trajectory is None else seconds(self.trajectory.header.stamp)

    def flying(self):
        return self.connected() and self.armed and self.mode == "GUIDED"

    def enable_problem(self):
        if not self.origin_ready:
            return "world origin not confirmed"
        if not self.connected():
            return "link lost"
        if not self.flying():
            return f"needs armed GUIDED (mode={self.mode}, armed={self.armed})"
        settings = self.args.settings_data
        if not self.fresh(self.position, settings["state_timeout_sim"]):
            return "no fresh pose"
        alt = float(self.position[0][2])
        band = self.link["enable_altitude_range"]
        if band is None:
            target, tol = settings["flight_altitude"], self.link["enable_altitude_tolerance"]
            band = (target - tol, target + tol)
        if not band[0] <= alt <= band[1] or (self.swarm and alt < 0.5):
            return f"altitude {alt:.2f} m outside enable range"
        return None

    def set_enabled(self, enabled, scheduled=False):
        self.mission.pending = None
        self.mission_error = None
        if not enabled and (self.enabled or self.swarm):
            self.cmd_pub.publish(Twist())
        self.enabled = enabled
        if not scheduled:
            self.trajectory = None
        band = self.link["enable_altitude_range"]
        self.hold_altitude = (float(self.position[0][2])
                              if self.enabled and band is not None else None)
        self.record("enable" if self.enabled else "disable", hold_altitude=self.hold_altitude)

    def on_enable(self, req, res):
        if req.data:
            problem = "START pending" if self.mission.pending is not None else self.enable_problem()
            if problem:
                res.success, res.message = False, problem
                return res
        self.set_enabled(bool(req.data))
        res.success = True
        res.message = ("disabled" if not self.enabled else
                       f"enabled, holding {self.hold_altitude:.2f} m" if self.hold_altitude is not None
                       else "enabled")
        return res

    def on_mission(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        cmd = self.mission.receive(msg.data, now, self.origin_id)
        if cmd == "STOP":
            self.set_enabled(False)
        elif cmd == "START":
            self.mission_error = "already enabled" if self.enabled else self.enable_problem()
            if self.mission_error:
                self.mission.pending = None
            self.record("start_request", t_start=self.mission.pending, error=self.mission_error)

    def start_if_due(self):
        start = self.mission.pending
        if start is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        problem = self.enable_problem()
        if now < start - 0.6:
            problem = "clock moved backwards"
        if not problem and now < start:
            return
        if not problem:
            stamp = self.trajectory_stamp()
            if now - start > 0.1:
                problem = "missed START"
            elif stamp is None or not 0 <= now - stamp <= self.args.settings_data["command_timeout_sim"]:
                problem = "no fresh trajectory"
        if problem:
            self.set_enabled(False)
            self.mission_error = problem
            self.record("start_cancelled", reason=problem)
            return
        # Keep the latest precomputed plan so all links can send on this tick.
        self.set_enabled(True, scheduled=True)
        self.last_start = start
        self.tick()

    def on_reset_origin(self, req, res):
        if self.swarm or not self.disarmed() or self.enabled:
            res.success, res.message = False, "requires single UAV, disabled and confirmed DISARM"
            return res
        self.latch.reset()
        self.latch_headings = []
        self.frame, self.position, self.trajectory = None, None, None
        self.origin_id, self.origin_ready = None, False
        res.success, res.message = True, "origin cleared; latching again"
        return res

    def tick(self):
        reason = "scheduled" if self.mission.pending is not None else "disabled"
        if self.enabled:
            if not self.flying():
                # Mode or arming changed under us (pilot, failsafe): stop commanding for good.
                self.set_enabled(False)
                reason = "disabled_flight_state_changed"
                self.record(reason, mode=self.mode, armed=self.armed)
            elif not self.fresh(self.position, self.args.settings_data["state_timeout_sim"]):
                reason = "stale_pose"
                self.cmd_pub.publish(Twist())
            else:
                position = self.position[0]
                now = self.get_clock().now().nanoseconds * 1e-9
                traj = self.trajectory
                elapsed = -1.0 if traj is None else now - seconds(traj.header.stamp)
                velocity, reason = velocity_command(None if traj is None else traj.points, elapsed,
                                                    position, self.args.settings_data, self.args.cfg, self.link,
                                                    self.hold_altitude)
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = map(float, self.frame.vector_to_enu(velocity[:2]))
                cmd.linear.z = float(velocity[2])
                self.cmd_pub.publish(cmd)
        if reason != self.last_reason:
            self.record(reason, position=None if self.position is None else self.position[0].tolist())
            self.last_reason = reason
        self.status_pub.publish(String(data=json.dumps({
            "stamp": self.get_clock().now().nanoseconds * 1e-9,
            "alt": self.rel_alt[0] if self.fresh(self.rel_alt, self.args.settings_data["state_timeout_sim"]) else None,
            "battery": self.battery[0] if self.fresh(self.battery, 3.0) else None,
            "enable_problem": self.enable_problem(), "t_start": self.mission.pending,
            "mission_error": self.mission_error, "last_start": self.last_start,
            "trajectory_stamp": self.trajectory_stamp(),
            **self.fix_data, "vehicle": self.vehicle_ns, "boot": self.boot, "disarmed": self.disarmed(),
            "origin_id": self.origin_id, "origin_ready": self.origin_ready,
            "reason": reason, "enabled": self.enabled, "origin": self.frame is not None,
            "connected": self.connected(), "mode": self.mode, "armed": self.armed,
            "hold_altitude": self.hold_altitude})))

    def record(self, event, **fields):
        if self.log:
            self.log.write(json.dumps({"wall": time.time(), "event": event, **fields}) + "\n")

    def destroy_node(self):
        if self.enabled:
            self.cmd_pub.publish(Twist())
        if self.log:
            self.log.close()
        super().destroy_node()


def main():
    run_node(SoloLink, "Bridge the real Solo (solo_bridge topics) and the MPC controller")
