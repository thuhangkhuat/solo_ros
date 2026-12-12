"""ROS adapter around the independent measured-state TeamController."""

import hashlib
import json
import time
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Path as RosPath
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker, MarkerArray

from .core.controller import TeamController, VehicleState
from .core.shared_plan import decode_plan, encode_plan
from .core.coordination import path_carrot
from .core.geometry import halfspace_polygon
from .core.cycles import CycleRunner, result_is_current, stopping_mismatch
from .core.parallel_controller import ParallelTeamController
from .core.sensors import PoseHistory, project_scan
from .core.tracking import ExactTargetTracker
from .fleet import mpc_prefix, select_uav, vehicle_status
from .ros_utils import (
    PLAN_QOS,
    pose_arrays,
    pose_message,
    qos_profile_sensor_data,
    run_node,
    seconds,
)


class Controller(Node):
    def __init__(self, args):
        local = args.local_uav
        self.local_names = [select_uav(args.names, local)] if local else args.names
        super().__init__(f"mpc_controller_{local}" if local else "mpc_controller")
        self.args = args
        self.execution = "p2p" if local else args.settings_data.get("controller_execution", "parallel")
        self.peer_plans = {}
        self.poses = {}
        self.velocities = {}
        self.accelerations = {}
        self.scans = {}
        self.fcu = {}
        self.histories = {
            n: PoseHistory(args.settings_data["frame_history_tolerance"])
            for n in args.names
        }
        self.observed = {}
        self.last_observation = -np.inf
        self.subscriptions_keep = []
        self.outputs = {}
        self.trajectories = {}
        self.visuals = {}
        self.yaw_hold = {}
        self.status_pubs = {
            n: self.create_publisher(String, f"{mpc_prefix(args.names, n)}/status", 10)
            for n in self.local_names
        }
        self.log = None
        if args.run_dir:
            self.log = open(Path(args.run_dir, "mpc.jsonl"), "a", buffering=1)
            package = Path(__file__).parent
            sources = {
                str(p.relative_to(package)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted(package.rglob("*.py"))
            }
            with open(
                Path(args.run_dir, "controller_sources.jsonl"), "a"
            ) as source_log:
                source_log.write(
                    json.dumps(
                        {"wall": time.time(), "sha256": sources, "config": args.cfg}
                    )
                    + "\n"
                )
        if local:
            self.plan_pub = self.create_publisher(String, f"/{local}/mpc/shared_plan", PLAN_QOS)
        for n in self.local_names:
            self.trajectories[n] = self.create_publisher(JointTrajectory, f"/{n}/mpc/trajectory", 10)
            self.outputs[n] = (
                self.create_publisher(PositionTarget, f"/{n}/mpc/reference", 10),
                self.create_publisher(RosPath, f"/{n}/mpc/prediction", 10),
            )
            # RViz only: hard corridor polygon and the grid path that seeds it.
            self.visuals[n] = (
                self.create_publisher(MarkerArray, f"/{n}/mpc/corridor", 10),
                self.create_publisher(RosPath, f"/{n}/mpc/path", 10),
            )
        for n in args.names:
            subscriptions = [
                (PoseStamped, "mpc/pose", self.pose),
                (TwistStamped, "mpc/velocity", self.velocity),
                (State, "mavros/state", self.state),
            ]
            if n in self.local_names:
                subscriptions.append((LaserScan, "scan", self.scan))
            else:
                self.create_subscription(String, f"/{n}/mpc/shared_plan",
                                         lambda msg, name=n: self.shared_plan(name, msg), PLAN_QOS)
            if args.settings_data["target_mode"] == "camera":
                subscriptions.append((PoseStamped, "target/observation", self.observation))
            for typ, suffix, cb in subscriptions:
                self.subscriptions_keep.append(
                    self.create_subscription(
                        typ,
                        f"/{n}/{suffix}",
                        lambda msg, name=n, fn=cb: fn(name, msg),
                        qos_profile_sensor_data,
                    )
                )
        if args.settings_data["target_mode"] == "ground_truth":
            self.subscriptions_keep.append(
                self.create_subscription(
                    PoseStamped,
                    "/target/ground_truth",
                    lambda msg: self.observation("ground_truth", msg),
                    10,
                )
            )
        cfg = dict(args.cfg)
        if args.run_dir:
            cfg['DIAGNOSTIC_DIR'] = str(Path(args.run_dir, 'optimizer-inputs'))
            cfg['DIAGNOSTIC_CAPTURE_CYCLES'] = args.settings_data.get('diagnostic_capture_cycles', 128)
        if local:
            self.team = TeamController(args.names, cfg, local_names=self.local_names)
            self.team.solvers[local].warm_up()
        else:
            self.team = ParallelTeamController(
                args.names, cfg,
                timeout=args.settings_data.get("controller_worker_timeout_wall", 1.0),
                startup_timeout=args.settings_data.get("controller_worker_startup_timeout_wall", 30.0),
                sequential=self.execution == 'sequential',
            )
        if args.settings_data["target_mode"] == "ground_truth":
            self.team.track = ExactTargetTracker(
                cfg['KF_PROCESS_NOISE_STD'], cfg['KF_OBS_NOISE_STD'])
        self.cycles = CycleRunner()
        self.cycle_context = None
        self.cycle_goal = None
        self.last_cycle_stamp = -np.inf
        try:
            # Poll completed work promptly. A start-only 10 Hz timer plus a separate
            # completion tick inserted two idle periods into every fleet cycle.
            self.create_timer(min(0.02, args.settings_data["control_period"]), self.tick)
        except BaseException:
            self.cycles.close()
            if isinstance(self.team, ParallelTeamController):
                self.team.close()
            raise

    def pose(self, n, msg):
        if msg.header.frame_id != "world":
            return
        p, q = pose_arrays(msg)
        stamp = seconds(msg.header.stamp)
        if (
            not np.isfinite(p).all()
            or not np.isfinite(q).all()
            or np.linalg.norm(q) < 0.9
        ):
            return
        if n in self.poses and stamp <= self.poses[n][2]:
            return
        self.poses[n] = (p, q, stamp)
        self.histories[n].add(stamp, p, q)

    def velocity(self, n, msg):
        stamp = seconds(msg.header.stamp)
        v = msg.twist.linear
        v = np.array([v.x, v.y, v.z])
        if msg.header.frame_id != 'world' or not np.isfinite(v).all():
            return
        old = self.velocities.get(n)
        if old and stamp <= old[1]:
            return
        if old:
            estimate = (v - old[0]) / (stamp - old[1])
            prev = self.accelerations.get(n, np.zeros(3))
            self.accelerations[n] = (
                0.3 * np.clip(estimate, -self.args.cfg["UMAX"], self.args.cfg["UMAX"])
                + 0.7 * prev
            )
        self.velocities[n] = (v, stamp)

    def scan(self, n, msg):
        self.scans[n] = msg

    def state(self, n, msg):
        self.fcu[n] = msg
        if not self.guided(n):
            self.peer_plans.pop(n, None)

    def guided(self, n):
        state = self.fcu.get(n)
        return state is not None and state.connected and state.armed and state.mode == "GUIDED"

    def shared_plan(self, n, msg):
        plan = decode_plan(msg.data, n, self.args.cfg, self.get_clock().now().nanoseconds * 1e-9)
        if plan and (n not in self.peer_plans or plan[0] > self.peer_plans[n][0]):
            self.peer_plans[n] = plan

    def prepare_peers(self, stamp):
        # Only mutate TeamController between worker cycles. Missing plans use
        # neighbor_predictions' measured position and velocity extrapolation.
        participants = {n for n in self.args.names if self.guided(n)}
        for n in self.args.names:
            if n in self.local_names:
                continue
            plan = self.peer_plans.get(n)
            self.team.stop_plans.pop(n, None)
            if n not in participants or not plan or not 0 <= stamp - plan[0] <= 3 * self.args.cfg["TIMESTEP"]:
                self.team.predictions[n], self.team.prediction_stamps[n] = None, -np.inf
                continue
            self.team.prediction_stamps[n], self.team.predictions[n], stop = plan
            if stop is not None:
                self.team.stop_plans[n] = stop
        return participants

    def observation(self, n, msg):
        sources = ("ground_truth",) if self.args.settings_data["target_mode"] == "ground_truth" else self.args.names
        if n not in sources:
            return
        stamp = seconds(msg.header.stamp)
        now = self.get_clock().now().nanoseconds * 1e-9
        position = pose_arrays(msg)[0]
        if (msg.header.frame_id != 'world' or not np.isfinite(position).all()
                or not 0 <= now - stamp <= self.args.settings_data['target_timeout_sim']):
            return
        if stamp > self.observed.get(n, -np.inf):
            self.observed[n] = stamp
        if (self.args.local_uav and n == "ground_truth"
                and self.args.settings_data.get("static_setpoint")
                and self.team.track.observed_at is not None):
            if stamp <= self.team.track.observed_at:
                return
            # A new static goal is a discontinuity, not target velocity.
            if not np.array_equal(position[:2], self.team.track.observation):
                cfg = self.args.cfg
                self.team.track = ExactTargetTracker(cfg["KF_PROCESS_NOISE_STD"], cfg["KF_OBS_NOISE_STD"])
        if self.team.track.observe(position, stamp):
            self.last_observation = stamp

    def tick(self):
        if self.cycles.future is not None:
            if not self.cycles.future.done():
                return
            start, now, stamp = self.cycle_context
            try:
                results = self.cycles.take()
                reason = ('partial_solver_failure' if any(
                    not out.get('nominal_ok', out['ok']) for out in results.values()) else 'ready')
            except Exception as exc:
                results, reason = {}, f'controller_error: {exc}'
                self.get_logger().error(reason)
            current = self.get_clock().now().nanoseconds * 1e-9
            if not result_is_current(stamp, current, self.cycles.started, self.args.settings_data):
                results, reason = {}, 'obsolete_cycle'
            elif not all(self.guided(n) for n in self.local_names):
                results, reason = {}, 'flight_state_changed'
            for n, out in results.items():
                if out['ok'] and not out.get('nominal_ok', True):
                    p, q, at = self.poses[n]
                    v, vt = self.velocities[n]
                    measured = VehicleState(p, v, self.accelerations.get(n, np.zeros(3)), q, at)
                    mismatch = stopping_mismatch(measured, out, stamp, self.args.cfg, velocity_stamp=vt)
                    if mismatch:
                        results[n] = dict(out, ok=False, reason=f'stop_plan_measured_state_changed: {mismatch}')
                        reason = 'partial_solver_failure'
            self._publish_cycle(start, now, stamp, reason, results)
            if reason != 'ready':
                return
        start = time.perf_counter()
        now = self.get_clock().now()
        stamp = now.nanoseconds * 1e-9
        if 0 <= stamp - self.last_cycle_stamp < self.args.settings_data['control_period'] - 1e-9:
            return
        self.last_cycle_stamp = stamp
        cfg = self.args.cfg
        settings = self.args.settings_data
        names = self.args.names
        reason = "ready"
        states = {}
        scans = {}
        results = {}
        if (not all(n in self.poses and n in self.velocities for n in names)
                or not all(n in self.scans for n in self.local_names)):
            reason = "waiting_for_measured_state_and_scans"
        elif not all(self.guided(n) for n in self.local_names):
            reason = "waiting_for_armed_guided_local" if self.args.local_uav else "waiting_for_armed_guided_fleet"
        elif (
            self.team.track.observed_at is None
            or not 0 <= stamp - self.team.track.observed_at <= settings[
                "target_timeout_sim" if settings["target_mode"] == "ground_truth"
                else "target_search_timeout_sim"
            ]
        ):
            reason = "target_unavailable"
        else:
            for n in names:
                p, q, at = self.poses[n]
                v, vt = self.velocities[n]
                if not all(0 <= stamp - value <= settings['state_timeout_sim'] for value in (at, vt)):
                    reason = "stale_state"
                    break
                states[n] = VehicleState(
                    p, v, self.accelerations.get(n, np.zeros(3)), q, at
                )
                if n not in self.local_names:
                    continue
                scan = self.scans[n]
                if len(scan.ranges) == 0 or not 0 <= stamp - seconds(scan.header.stamp) <= settings['sensor_timeout_sim']:
                    reason = "stale_scan"
                    break
                try:
                    sp, sq = self.histories[n].at(seconds(scan.header.stamp))
                    from scipy.spatial.transform import Rotation

                    # LiDAR pose in the body frame; the default is the simulated mount.
                    mount = settings.get("lidar_mount", {})
                    sp = sp + Rotation.from_quat(sq).apply(mount.get("xyz", [0.0, 0.0, 0.08]))
                    if mount.get("yaw", 0.0):
                        sq = (Rotation.from_quat(sq) * Rotation.from_euler("z", mount["yaw"])).as_quat()
                    ranges = np.asarray(scan.ranges, float)
                    if settings.get("scan_nan_is_no_return", False):
                        # Drivers that report "no echo" as NaN (LD19 outdoors): free to range_max.
                        ranges = np.where(np.isnan(ranges), np.inf, ranges)
                    scans[n] = project_scan(
                        ranges,
                        scan.angle_min,
                        scan.angle_increment,
                        # Rays shorter than this hit the airframe (legs, props).
                        max(scan.range_min, settings.get("scan_min_range", 0.0)),
                        scan.range_max,
                        sp,
                        sq,
                        seconds(scan.header.stamp),
                        neighbors=[self.histories[k].at(seconds(scan.header.stamp))[0]
                                   for k in names if k != n],
                        neighbor_radius=cfg["ROBOT_RADIUS"] + 0.15,
                        height_tolerance=settings["scan_height_tolerance"],
                    )
                except ValueError:
                    reason = "scan_pose_unavailable"
                    break
                if len(scans[n].endpoints) < len(scan.ranges) * settings.get("min_valid_scan_fraction", 0.7):
                    reason = "insufficient_valid_scan"
                    break
            if reason == "ready":
                seers = {
                    n
                    for n, at in self.observed.items()
                    if 0 <= stamp - at < settings["sensor_timeout_sim"]
                }
                if settings["target_mode"] == "ground_truth":
                    # Geometric tracking/formation gates need no camera visibility.
                    target = self.team.track.position(stamp)
                    seers = {
                        n
                        for n in names
                        if max(abs(self.poses[n][0][:2] - target))
                        <= cfg["VIEWING_RADIUS"]
                    }
                self.cycle_context = start, now, stamp
                if settings["target_mode"] == "ground_truth":
                    self.cycle_goal = target.tolist()
                kwargs = {"participants": self.prepare_peers(stamp)} if self.args.local_uav else {}
                self.cycles.submit(self.team.step, states, scans, stamp, seers, tracker=self.team.track, **kwargs)
                return
        self._publish_cycle(start, now, stamp, reason, results)

    @staticmethod
    def _path_heading(out, position):
        """Bearing to the grid path 1 m ahead; flips expose left/right replanning."""
        path = out.get("path")
        if path is None or len(path) < 2:
            return None
        carrot = path_carrot(position, path, 1.0)
        delta = (np.asarray(path)[-1, :2] if carrot is None else carrot) - position[:2]
        return None if np.linalg.norm(delta) < 1e-6 else float(np.arctan2(delta[1], delta[0]))

    def _target_yaw(self, n):
        """World yaw facing the target estimate, or None when yaw is not commanded.

        Within viewing_radius the last heading is held: the bearing to a target
        directly below the vehicle is noise and would spin it in place.
        """
        if self.args.settings_data.get("yaw_mode", "none") != "target":
            return None
        estimate = self.team.track.x
        if estimate is not None and n in self.poses:
            delta = np.asarray(estimate[:2]) - self.poses[n][0][:2]
            if np.linalg.norm(delta) > self.args.cfg["VIEWING_RADIUS"]:
                self.yaw_hold[n] = float(np.arctan2(delta[1], delta[0]))
        return self.yaw_hold.get(n)

    def _publish_visuals(self, n, out, now):
        altitude = self.args.settings_data["flight_altitude"]
        corridor = out.get("corridor")
        polygon = halfspace_polygon(*corridor) if corridor is not None else np.empty((0, 2))
        markers = MarkerArray()
        if len(polygon) < 3:
            markers.markers.append(Marker(action=Marker.DELETEALL))
        else:
            corners = [Point(x=float(x), y=float(y), z=float(altitude)) for x, y in polygon]
            outline = Marker(ns="corridor", id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
            outline.points = corners + corners[:1]
            outline.scale.x = 0.05
            fill = Marker(ns="corridor_fill", id=1, type=Marker.TRIANGLE_LIST, action=Marker.ADD)
            for a, b in zip(corners[1:-1], corners[2:]):
                fill.points.extend([corners[0], a, b])
            fill.scale.x = fill.scale.y = fill.scale.z = 1.0
            for marker, alpha in ((outline, 1.0), (fill, 0.2)):
                marker.header.frame_id = "world"
                marker.header.stamp = now.to_msg()
                marker.pose.orientation.w = 1.0
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.0, 0.8, 1.0, alpha
                markers.markers.append(marker)
        self.visuals[n][0].publish(markers)
        if out.get("path") is not None:
            path = RosPath()
            path.header.frame_id = "world"
            path.header.stamp = now.to_msg()
            path.poses = [pose_message([x, y, altitude], now.to_msg()) for x, y in out["path"]]
            self.visuals[n][1].publish(path)

    def _publish_cycle(self, start, now, stamp, reason, results):
        settings = self.args.settings_data
        # A completed solve may already be obsolete. Publisher checks age too.
        for n, out in results.items():
            self._publish_visuals(n, out, now)
            if not out["ok"]:
                continue
            if self.args.local_uav:
                plan = encode_plan(n, stamp, self.args.cfg["TIMESTEP"], out["prediction"],
                                   self.team.stop_plans.get(n))
                self.plan_pub.publish(String(data=plan))
            msg = PositionTarget()
            msg.header.stamp = now.to_msg()
            msg.header.frame_id = "world"
            msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            msg.type_mask = PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE
            yaw = self._target_yaw(n)
            if yaw is not None:
                msg.yaw = yaw
                msg.type_mask = PositionTarget.IGNORE_YAW_RATE
            msg.position.x, msg.position.y = map(float, out["position"])
            msg.position.z = settings["flight_altitude"]
            msg.velocity.x, msg.velocity.y = map(float, out["velocity"])
            msg.acceleration_or_force.x, msg.acceleration_or_force.y = map(
                float, out["acceleration"]
            )
            self.outputs[n][0].publish(msg)
            trajectory = JointTrajectory()
            trajectory.header = msg.header
            trajectory.joint_names = ['x', 'y']
            controls = out.get('controls')
            if controls is not None:
                for k, row in enumerate(out['prediction']):
                    at = int(round(k * self.args.cfg['TIMESTEP'] * 1e9))
                    trajectory.points.append(JointTrajectoryPoint(
                        positions=list(map(float, row[:2])),
                        velocities=list(map(float, row[2:4])),
                        accelerations=list(map(float, controls[min(k, len(controls) - 1)])),
                        time_from_start=Duration(sec=at // 10**9, nanosec=at % 10**9)))
                self.trajectories[n].publish(trajectory)
            path = RosPath()
            path.header = msg.header
            path.poses = [
                pose_message([x[0], x[1], settings["flight_altitude"]], now.to_msg())
                for x in out["prediction"]
            ]
            self.outputs[n][1].publish(path)
        # Callbacks can receive a newer target while this cycle is solving.
        # Freshness describes the live input when reporting, not the solve's
        # earlier timestamp (which could produce a negative observation age).
        reported_at = self.get_clock().now().nanoseconds * 1e-9
        target_age = (None if self.team.track.observed_at is None
                      else reported_at - self.team.track.observed_at)
        record = {
            "stamp": stamp,
            "wall": time.time(),
            "compute_ms": 1000 * (time.perf_counter() - start),
            "execution": self.execution,
            "fleet": self.args.names,
            "local_uav": self.args.local_uav,
            "reason": reason,
            "leader": self.team.leader,
            "controller_modes": self.team.modes,
            "assignment": self.team.assignment,
            "slot_scales": self.team.slot_scales,
            "target_mode": settings["target_mode"],
            "target_input_fresh": target_age is not None and 0 <= target_age <= settings['target_timeout_sim'],
            "target_observation_age": target_age,
            "target_estimate": None
            if self.team.track.x is None
            else self.team.track.x.tolist(),
            "vehicles": {
                n: {
                    "position": p.tolist(),
                    "velocity": self.velocities.get(n, (np.zeros(3), 0))[0].tolist(),
                    "result": results.get(n, {}).get("reason", reason),
                    "nominal_ok": results.get(n, {}).get("nominal_ok", False),
                    "solver_status": results.get(n, {}).get("solver_status"),
                    "solver_ms": results.get(n, {}).get("solver_ms"),
                    "command_velocity": (None if results.get(n, {}).get("velocity") is None
                                         else np.asarray(results[n]["velocity"]).tolist()),
                    "path_heading": self._path_heading(results.get(n, {}), p),
                    **{
                        key: results.get(n, {}).get(key)
                        for key in (
                            "worker_pid", "cycle", "mapping_ms", "path_ms", "corridor_ms",
                            "solver_iterations", "planning_and_solve_ms",
                            "map_started_wall", "map_finished_wall",
                            "solve_started_wall", "solve_finished_wall", "corridor_faces",
                            "corridor_used_faces",
                        )
                    },
                    "armed": bool(n in self.fcu and self.fcu[n].armed),
                    "mode": self.fcu[n].mode if n in self.fcu else None,
                }
                for n, (p, q, at) in self.poses.items()
            },
        }
        if self.args.local_uav:
            name = self.args.local_uav
            scan = self.scans.get(name)
            record["scan_stamp"] = None if scan is None or len(scan.ranges) == 0 else seconds(scan.header.stamp)
            record["obstacle_m"] = None
            if scan is not None:
                low = max(scan.range_min, settings.get("scan_min_range", 0.0))
                record["obstacle_m"] = min((x for x in scan.ranges if low <= x < scan.range_max), default=None)
            record["tag_stamp"] = self.observed.get(name)
            record["goal"] = self.cycle_goal
        text = json.dumps(record)
        for name, publisher in self.status_pubs.items():
            payload = text
            if len(self.args.names) > 1:
                payload = json.dumps(vehicle_status(record, name))
            publisher.publish(String(data=payload))
        if self.log:
            self.log.write(text + "\n")

    def destroy_node(self):
        self.cycles.close()
        if isinstance(self.team, ParallelTeamController):
            self.team.close()
        if self.log:
            self.log.close()
        return super().destroy_node()


def main():
    run_node(
        Controller, "Multi-UAV MPC using measured ROS states and sensor observations"
    )
