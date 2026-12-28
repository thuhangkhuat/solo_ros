"""Adapter between solo_bridge (/<vehicle>/*) and the MPC controller for the real 3DR Solo.

State: /<vehicle>/global_position + rel_alt + heading_deg -> /<uav>/mpc/pose (world),
/<vehicle>/velocity -> /<uav>/mpc/velocity, /<vehicle>/mode + armed + link_ok ->
/<uav>/mavros/state (message type only; no MAVROS), TF world -> <vehicle>/base_link.
Command: /<uav>/mpc/trajectory -> /<vehicle>/cmd_vel (ENU velocity) at publish_rate,
only after /mpc/enable while armed in GUIDED at flight altitude.

The world origin latches from the first fixes on the ground (disarmed). The
node never arms, changes mode or takes off; use the bridge services for that.
Like the simulation's setpoint node it never imports the optimizer.
"""

import json
import math
import os
import time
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

from .core.solo_link import (LocalFrame, OriginLatch, predict_state, takeoff_field_yaw, velocity_command,
                              yaw_quaternion)
from .ros_utils import pose_message, qos_profile_sensor_data, run_node, seconds

LINK_DEFAULTS = dict(
    vehicle=None,                # bridge namespace (/solo3/...); None = $SOLO_NAME, else solo3
    origin_samples=20,           # fixes averaged for the world origin (2 s at 10 Hz)
    field_yaw_deg=0.0,           # world +x, degrees CCW from east; "takeoff_heading": world +y = nose
    tracking_kp=0.8,             # 1/s, planned-position correction on the velocity command
    command_lead=0.0,            # s: sample the plan ahead to cover the FCU velocity-loop lag
    max_tracking_error=1.5,      # m from the planned position -> hover
    command_speed_margin=0.1,    # m/s allowed above VMAX after correction
    geofence_margin=1.0,         # m outside the scenario bounds -> hover
    link_timeout_wall=1.5,       # s without a fix or link_ok -> link lost
    enable_altitude_tolerance=0.5,  # m from flight_altitude required to enable
    # [min, max] m: enable anywhere in this band and hold the altitude it was enabled at,
    # instead of flight_altitude +- tolerance (no altitude jump at hand-over). None: off.
    enable_altitude_range=None,
    # Latency compensation (0 = off). While the MPC has control, the pose/velocity handed
    # to the controller (and used for the command correction) are the measured ones carried
    # forward to now with the commands sent since: the GPS/EKF state is predict_measurement_delay
    # s old and the FCU follows a command predict_command_delay s later with lag predict_tau.
    predict_measurement_delay=0.0,
    predict_command_delay=0.0,
    predict_tau=0.3,
)


class SoloLink(Node):
    def __init__(self, args):
        super().__init__("solo_link")
        if len(args.names) != 1:
            raise ValueError("solo_link drives exactly one vehicle")
        self.args = args
        self.name = n = args.names[0]
        self.link = {**LINK_DEFAULTS, **args.settings_data.get("solo_link", {})}
        sv = (self.link["vehicle"] or os.environ.get("SOLO_NAME", "solo3")).strip("/")
        self.vehicle_ns = sv
        self.latch = OriginLatch(self.link["origin_samples"])
        self.latch_headings = []
        self.frame = None
        self.rel_alt = self.heading = None      # (value, monotonic time)
        self.mode, self.armed = None, False
        self.link_ok = (False, -math.inf)
        self.last_fix = -math.inf
        self.position = None                    # (world xyz, stamp, monotonic time)
        self.velocity = None                    # (world xy, monotonic time) as measured
        self.commands = []                      # [(monotonic time, world vxy)] sent while enabled
        self.trajectory = None
        self.enabled = False
        self.hold_altitude = None               # m, set at enable when enable_altitude_range is used
        self.last_reason = None
        self.guard_observation = self.declare_parameter("guard_target_observation", False).value
        self.observation_timeout = 0.5
        self.observation_stamp = None
        self.observation_count = 0
        self.resume_after = None
        self.log = (open(Path(args.run_dir, "solo_link.jsonl"), "a", buffering=1)
                    if args.run_dir else None)

        self.pose_pub = self.create_publisher(PoseStamped, f"/{n}/mpc/pose", qos_profile_sensor_data)
        self.velocity_pub = self.create_publisher(TwistStamped, f"/{n}/mpc/velocity", qos_profile_sensor_data)
        self.state_pub = self.create_publisher(State, f"/{n}/mavros/state", qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, f"/{sv}/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/mpc/link_status", 10)
        self.tf = TransformBroadcaster(self)
        for typ, topic, cb in (
            (NavSatFix, f"/{sv}/global_position", self.on_fix),
            (Float64, f"/{sv}/rel_alt", lambda m: setattr(self, "rel_alt", (m.data, time.monotonic()))),
            (Float64, f"/{sv}/heading_deg", lambda m: setattr(self, "heading", (m.data, time.monotonic()))),
            (TwistStamped, f"/{sv}/velocity", self.on_velocity),
            (String, f"/{sv}/mode", lambda m: setattr(self, "mode", m.data)),
            (Bool, f"/{sv}/armed", lambda m: setattr(self, "armed", m.data)),
            (Bool, f"/{sv}/link_ok", lambda m: setattr(self, "link_ok", (m.data, time.monotonic()))),
        ):
            self.create_subscription(typ, topic, cb, 10)
        self.create_subscription(JointTrajectory, f"/{n}/mpc/trajectory", self.on_trajectory,
                                 qos_profile_sensor_data)
        if self.guard_observation:
            self.create_subscription(PoseStamped, f"/{n}/target/observation",
                                     self.on_observation, 10)
        self.create_service(SetBool, "/mpc/enable", self.on_enable)
        self.create_service(Trigger, "/mpc/reset_origin", self.on_reset_origin)
        self.create_timer(0.1, self.publish_state)
        self.create_timer(1.0 / args.settings_data["publish_rate"], self.tick)
        self.get_logger().info(f"solo_link for {n}: waiting for {self.latch.samples} fixes on the ground")

    # ------------------------------------------------------------ state
    def fresh(self, item, timeout):
        return item is not None and time.monotonic() - item[-1] <= timeout

    def connected(self):
        timeout = self.link["link_timeout_wall"]
        return (self.link_ok[0] and self.fresh(self.link_ok, timeout)
                and time.monotonic() - self.last_fix <= timeout)

    def on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(msg.latitude):
            return
        self.last_fix = time.monotonic()
        if self.frame is None:
            if self.armed:
                self.get_logger().error("armed before the world origin latched; disarm and wait",
                                        throttle_duration_sec=5.0)
                return
            from_heading = self.link["field_yaw_deg"] == "takeoff_heading"
            if from_heading:
                if not self.fresh(self.heading, self.args.settings_data["state_timeout_sim"]):
                    return                      # the field axes need the parked heading too
                self.latch_headings.append(self.heading[0])
            if self.latch.add(msg.latitude, msg.longitude):
                start = self.args.scenario_data["starts"][0]
                field_yaw = (takeoff_field_yaw(self.latch_headings) if from_heading
                             else math.radians(float(self.link["field_yaw_deg"])))
                self.frame = LocalFrame(*self.latch.origin(), start, field_yaw)
                self.record("origin", lat=self.frame.lat0, lon=self.frame.lon0, world_start=start[:2],
                            field_yaw_deg=math.degrees(field_yaw))
                self.get_logger().info(f"world origin latched: lat {self.frame.lat0:.7f} "
                                       f"lon {self.frame.lon0:.7f} -> world {start[:2]}, world +x "
                                       f"{math.degrees(field_yaw):.1f} deg CCW from east")
            return
        timeout = self.args.settings_data["state_timeout_sim"]
        if not (self.fresh(self.rel_alt, timeout) and self.fresh(self.heading, timeout)):
            return                              # no pose without height and heading
        xy = self.frame.position(msg.latitude, msg.longitude)
        position = np.array([*xy, self.rel_alt[0]])
        yaw = self.frame.yaw(self.heading[0])
        stamp = msg.header.stamp
        delay = self.link["predict_measurement_delay"]
        if delay > 0 and self.enabled and self.velocity is not None:
            # Hand the controller where the Solo is now, not where the GPS saw it.
            mono = time.monotonic()
            # pose and velocity come from the same relay P line: both are `delay` s old
            xy, vxy = predict_state(position, self.velocity[0], delay, self.commands, mono,
                                    self.link["predict_command_delay"], self.link["predict_tau"])
            position = np.array([*xy, position[2]])
            stamp = self.get_clock().now().to_msg()
            self.publish_velocity(vxy, self.velocity[2], stamp)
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
        self.velocity = (xy, time.monotonic(), float(v.z))
        if self.link["predict_measurement_delay"] > 0 and self.enabled:
            return                              # on_fix publishes the predicted velocity
        self.publish_velocity(xy, v.z, msg.header.stamp)

    def publish_velocity(self, xy, vz, stamp):
        out = TwistStamped()
        out.header.stamp, out.header.frame_id = stamp, "world"
        out.twist.linear.x, out.twist.linear.y, out.twist.linear.z = float(xy[0]), float(xy[1]), float(vz)
        self.velocity_pub.publish(out)

    def publish_state(self):
        msg = State()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.connected = bool(self.connected() and self.frame is not None)
        msg.armed = bool(self.armed)
        msg.guided = self.mode == "GUIDED"
        msg.mode = self.mode or ""
        self.state_pub.publish(msg)

    # ---------------------------------------------------------- command
    def on_trajectory(self, msg):
        if msg.header.frame_id == "world" and list(msg.joint_names) == ["x", "y"]:
            self.trajectory = msg

    def on_observation(self, msg):
        stamp = seconds(msg.header.stamp)
        now = seconds(self.get_clock().now().to_msg())
        if msg.header.frame_id != "world" or not 0 <= now - stamp < self.observation_timeout:
            return
        previous = self.observation_stamp
        if previous is not None and stamp <= previous:
            return
        if previous is None or now - previous >= self.observation_timeout:
            self.observation_count = 0
            self.resume_after = None
            self.trajectory = None
        self.observation_stamp = stamp
        self.observation_count += 1
        if self.observation_count == 3:
            self.resume_after = now

    def observation_block_reason(self, now, traj):
        if not self.guard_observation:
            return None
        if self.observation_stamp is None or not 0 <= now - self.observation_stamp < self.observation_timeout:
            self.observation_stamp = None
            self.observation_count = 0
            self.resume_after = None
            return "stale_target_observation"
        if self.resume_after is None:
            return "waiting_for_target_observations"
        if traj is None or seconds(traj.header.stamp) < self.resume_after:
            return "waiting_for_target_trajectory"
        return None

    def flying(self):
        return self.connected() and self.armed and self.mode == "GUIDED"

    def on_enable(self, req, res):
        if req.data:
            settings = self.args.settings_data
            band = self.link["enable_altitude_range"]
            problem = (
                "no world origin" if self.frame is None else
                "link lost" if not self.connected() else
                f"needs armed GUIDED (mode={self.mode}, armed={self.armed})" if not self.flying() else
                "no fresh pose" if not self.fresh(self.position, settings["state_timeout_sim"]) else
                f"altitude {self.position[0][2]:.2f} m is not within {band[0]}-{band[1]} m"
                if band is not None and not band[0] <= self.position[0][2] <= band[1] else
                None if band is not None else
                f"altitude {self.position[0][2]:.2f} m is not within "
                f"{self.link['enable_altitude_tolerance']} m of {settings['flight_altitude']} m"
                if abs(self.position[0][2] - settings["flight_altitude"]) > self.link["enable_altitude_tolerance"]
                else None)
            if problem:
                res.success, res.message = False, problem
                return res
        elif self.enabled:
            self.cmd_pub.publish(Twist())         # stop now; the bridge hovers on silence anyway
        self.enabled = bool(req.data)
        self.trajectory = None
        self.commands = []
        band = self.link["enable_altitude_range"]
        self.hold_altitude = (float(self.position[0][2])
                              if self.enabled and band is not None else None)
        self.record("enable" if self.enabled else "disable", hold_altitude=self.hold_altitude)
        res.success = True
        res.message = ("disabled" if not self.enabled else
                       f"enabled, holding {self.hold_altitude:.2f} m" if self.hold_altitude is not None
                       else "enabled")
        return res

    def on_reset_origin(self, req, res):
        if self.armed:
            res.success, res.message = False, "refused while armed"
            return res
        self.latch.reset()
        self.latch_headings = []
        self.frame, self.position = None, None
        res.success, res.message = True, "origin cleared; latching again"
        return res

    def tick(self):
        reason = "disabled"
        if self.enabled:
            if not self.flying():
                # Mode or arming changed under us (pilot, failsafe): stop commanding for good.
                self.enabled = False
                reason = "disabled_flight_state_changed"
                self.record(reason, mode=self.mode, armed=self.armed)
            elif not self.fresh(self.position, self.args.settings_data["state_timeout_sim"]):
                reason = "stale_pose"
                self.cmd_pub.publish(Twist())
            else:
                position = self.position[0]
                now = seconds(self.get_clock().now().to_msg())
                traj = self.trajectory
                blocked = self.observation_block_reason(now, traj)
                if blocked:
                    self.trajectory = traj = None
                elapsed = -1.0 if traj is None else now - seconds(traj.header.stamp)
                velocity, reason = velocity_command(None if traj is None else traj.points, elapsed,
                                                    position, self.args.settings_data, self.args.cfg, self.link,
                                                    self.hold_altitude)
                reason = blocked or reason
                mono = time.monotonic()
                self.commands.append((mono, np.asarray(velocity[:2], float)))
                while self.commands and self.commands[0][0] < mono - 3.0:
                    self.commands.pop(0)
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = map(float, self.frame.vector_to_enu(velocity[:2]))
                cmd.linear.z = float(velocity[2])
                self.cmd_pub.publish(cmd)
        if reason != self.last_reason:
            self.record(reason, position=None if self.position is None else self.position[0].tolist())
            self.last_reason = reason
        self.status_pub.publish(String(data=json.dumps({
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
