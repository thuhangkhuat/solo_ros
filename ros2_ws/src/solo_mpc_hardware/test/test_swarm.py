"""Offline protocol checks and two real MPC solves on a synchronous, in-memory ROS bus."""
from collections import defaultdict
import json
import os
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from solo_mpc_hardware.core.mission import Mission
from solo_mpc_hardware.core.mpc_rust import find_library
from solo_mpc_hardware.core.shared_plan import StopPlan, decode_plan, encode_plan
from solo_mpc_hardware.settings import load_settings
from solo_bridge.swarm_gate import parse_goal, preflight

CONFIG = Path(__file__).resolve().parents[1] / "config"
TRACK = CONFIG.parents[1] / "solo_bridge/config/swarm_track.yaml"


def arguments(camera=False):
    scenario, settings, cfg = load_settings(CONFIG / "swarm_field.yaml",
                                            TRACK if camera else CONFIG / "swarm_setpoint.yaml")
    return NS(names=["uav1", "uav2"], settings_data=settings, cfg=cfg, scenario_data=scenario,
              run_dir="", local_uav=None, uav=None)


class ProtocolTest(unittest.TestCase):
    def test_stop_supersedes_repeated_and_reordered_start(self):
        m = Mission()
        start = '{"cmd":"START","t_start":10.5,"origin_id":"a"}'
        for bad in ("bad", "null", "[]", '{"cmd":"START","t_start":NaN}'):
            self.assertIsNone(m.receive(bad, 10, "a"))
        self.assertIsNone(m.receive(start, 10, "b"))
        self.assertEqual(m.receive(start, 10, "a"), "START")
        self.assertIsNone(m.receive(start, 10.1, "a"))
        self.assertEqual(m.receive('{"cmd":"STOP"}', 10.2, None), "STOP")
        self.assertIsNone(m.receive(start, 10.3, "a"))
        self.assertIsNone(m.pending)
        self.assertIsNone(Mission().receive(start, 10.6, "a"))

    def test_shared_plan(self):
        cfg = arguments().cfg
        states = np.ones((9, 6))
        stop = StopPlan(states * 2, np.ones((8, 2)), 9.8)
        text = encode_plan("uav1", 10, 0.2, states, stop)
        stamp, pred, backup = decode_plan(text, "uav1", cfg, 10.1)
        self.assertEqual((stamp, backup.stamp), (10, 9.8))
        np.testing.assert_array_equal(pred, states)
        np.testing.assert_array_equal(backup.states, stop.states)
        np.testing.assert_array_equal(backup.controls, stop.controls)
        self.assertIsNone(decode_plan(text, "uav2", cfg, 10.1))
        self.assertIsNone(decode_plan(text, "uav1", cfg, 10.7))
        for bad in ("{", "null", text.replace("1.0", "NaN"), text.replace("0.2", "0.1"),
                    json.dumps(dict(json.loads(text), prediction=[[1]]))):
            self.assertIsNone(decode_plan(bad, "uav1", cfg, 10.1))

    def test_preflight(self):
        args = arguments(camera=True)
        self.assertFalse(args.settings_data["solo_link"]["single_takeoff_frame"])
        links = {n: dict(vehicle=n, connected=True, origin_id="a", origin_ready=True, armed=True,
                         mode="GUIDED", alt=2.5, stamp=10, trajectory_stamp=10, enabled=False,
                         enable_problem=None) for n in args.names}
        status = {n: dict(stamp=10, local_uav=n, fleet=args.names, target_mode="camera", reason="ready",
                          scan_stamp=10, target_input_fresh=True) for n in args.names}
        def gate():
            return preflight(args, links, status, 10.1, None)
        self.assertIn("fleet", gate())
        status["uav2"]["tag_stamp"] = 10
        self.assertFalse(gate())
        for row, changes in ((links["uav1"], dict(stamp=9, connected=False, origin_id="b", origin_ready=False,
                                                   vehicle="uav2", alt=0.4, mode="LOITER", armed=False,
                                                   enabled=True, enable_problem="stale", t_start=10.5, trajectory_stamp=8)),
                             (status["uav1"], dict(target_mode="ground_truth", reason="stale_state",
                                                    target_input_fresh=False, stamp=8, scan_stamp=8))):
            for key, value in changes.items():
                with self.subTest(key=key), patch.dict(row, {key: value}):
                    self.assertTrue(gate())
        self.assertEqual(parse_goal("-3,5", args.cfg), [-3, 5])
        for bad in ("NaN,0", "25,0", "1", "0,inf"):
            with self.assertRaises(ValueError):
                parse_goal(bad, args.cfg)


class Bus:
    """Only replace ROS transport and clocks. No network, motors or flight hardware."""
    def __init__(self):
        self.now = 100.0
        self.callbacks = defaultdict(list)
        self.sent = defaultdict(list)

    def clock(self):
        nanos = round(self.now * 1e9)
        return NS(nanoseconds=nanos, to_msg=lambda: NS(sec=nanos // 10**9, nanosec=nanos % 10**9))

    def send(self, topic, msg):
        self.sent[topic].append(msg)
        for callback in self.callbacks[topic]:
            callback(msg)

    def modules(self):
        bus = self

        class Node:
            def __init__(self, name):
                self.get_clock = lambda: NS(now=bus.clock)
                self.create_subscription = lambda typ, topic, cb, qos: bus.callbacks[topic].append(cb)
                self.create_publisher = lambda typ, topic, qos: NS(publish=lambda msg: bus.send(topic, msg))
                self.create_client = MagicMock(side_effect=lambda *args: MagicMock())
                self.create_timer = self.create_service = self.destroy_node = MagicMock()
                self.get_logger = MagicMock()

        modules = {name: MagicMock() for name in (
            "rclpy", "rclpy.node", "rclpy.signals", "rclpy.qos", "geometry_msgs.msg",
            "sensor_msgs.msg", "std_msgs.msg", "nav_msgs.msg", "trajectory_msgs.msg", "tf2_ros",
            "mavros_msgs.msg", "builtin_interfaces.msg", "visualization_msgs.msg", "solo_interfaces.srv",
            "std_srvs.srv", "curses", "_pydecomp")}
        modules["rclpy.node"].Node = Node
        modules["std_msgs.msg"].String = NS
        modules["solo_interfaces.srv"].SetMode.Request = NS
        modules["builtin_interfaces.msg"].Duration = NS
        modules["trajectory_msgs.msg"].JointTrajectoryPoint = NS
        modules["trajectory_msgs.msg"].JointTrajectory = lambda: NS(points=[])
        modules["geometry_msgs.msg"].PoseStamped = lambda: NS(
            header=NS(), pose=NS(position=NS(), orientation=NS()))
        modules["geometry_msgs.msg"].Twist = lambda: NS(linear=NS(x=0., y=0., z=0.))
        modules["mavros_msgs.msg"].State = lambda: NS(header=NS())
        return modules


@unittest.skipUnless(find_library(), "build the native Rust MPC library for the integration test")
class SwarmTest(unittest.TestCase):
    def setUp(self):
        self.bus = Bus()
        for context in (patch.dict("sys.modules", self.bus.modules()),
                        patch.dict(os.environ, SOLO_MPC_BACKEND="rust-native")):
            context.start()
            self.addCleanup(context.stop)

    def launch(self, camera=False, positions=(0., 3.)):
        from solo_mpc_hardware.controller_node import Controller
        from solo_mpc_hardware.solo_link_node import SoloLink
        from solo_bridge.swarm_commander import SwarmCommander
        self.args = arguments(camera)
        self.positions = positions
        self.args.names = [f"uav{i+1}" for i in range(len(positions))]
        self.commander = SwarmCommander(self.args)
        self.controllers, self.links = [], []
        for i, name in enumerate(self.args.names):
            args = NS(**dict(vars(self.args), uav=name, local_uav=name))
            os.environ["SOLO_NAME"] = f"solo{i+1}"
            link = SoloLink(args)
            link.origin_ready, link.origin_id = True, "origin"
            link.set_frame(10., 106., 0., "origin")
            link.mode, link.armed = "GUIDED", True
            ctrl = Controller(args)
            ctrl._publish_visuals = MagicMock()
            self.addCleanup(ctrl.destroy_node)
            self.controllers.append(ctrl)
            self.links.append(link)
        self.assertEqual(set(self.controllers[0].outputs), {"uav1"})
        self.assertEqual(len(self.bus.callbacks["/uav2/scan"]), 1)

    def refresh(self):
        import time
        from solo_mpc_hardware.ros_utils import pose_message
        stamp = self.bus.clock().to_msg()
        for i, link in enumerate(self.links):
            link.last_fix = time.monotonic()
            link.link_ok, link.rel_alt = (True, link.last_fix), (2.5, link.last_fix)
            p = np.array([self.positions[i], 0., 2.5])
            link.position = (p, self.bus.now, link.last_fix)
            link.publish_state()
            link.pose_pub.publish(pose_message(p, stamp))
            header = NS(stamp=stamp, frame_id="world")
            link.velocity_pub.publish(NS(header=header, twist=NS(linear=NS(x=0., y=0., z=0.))))
            self.bus.send(f"/{link.name}/scan", NS(header=header, ranges=[np.inf]*90, range_min=0.1,
                          range_max=8., angle_min=0., angle_increment=2*np.pi/90))
            link.tick()

    def solve(self):
        for ctrl in self.controllers:
            ctrl.tick()
            if ctrl.cycles.future:
                ctrl.cycles.future.result(timeout=10)
                ctrl.tick()
        for link in self.links:
            link.tick()

    def test_peer_camera(self):
        self.launch(camera=True)
        from solo_mpc_hardware.ros_utils import pose_message
        self.refresh()
        self.bus.send("/uav2/target/observation", pose_message([3., 0., 0.], self.bus.clock().to_msg()))
        self.solve()
        self.assertEqual(self.controllers[0].team.leader, "uav2")
        self.assertFalse(self.commander.gate(self.bus.now))
        self.links[1].mode = "LOITER"
        self.bus.now += 0.25
        self.refresh()
        self.solve()
        team = self.controllers[0].team
        self.assertIsNone(team.leader)
        self.assertIsNone(team.predictions["uav2"])
        self.assertEqual(team.solver_inputs["uav1"]["nb_flags"], [1.0])
        self.assertEqual(len(self.bus.sent["/uav1/mpc/trajectory"]), 2)
        self.assertEqual(len(self.bus.sent["/uav2/mpc/trajectory"]), 1)

    def test_three_uav_slots(self):
        self.launch(positions=(0., -1.4, 1.4))
        c = self.commander
        c.goal = [0.2, 0.]
        for _ in range(self.args.cfg["K_IN_THRESHOLD"]):
            self.bus.now += 0.21
            c.publish_goal()
            self.refresh()
            self.solve()
        self.assertFalse(c.gate(self.bus.now), list(c.lines()))
        for ctrl in self.controllers:
            self.assertEqual(ctrl.team.leader, "uav1")
            self.assertEqual(ctrl.team.assignment, {"uav2": 0, "uav3": 1})
            self.assertEqual(len(ctrl.team.stop_plans), 3)

    def test_setpoint_mission(self):
        self.launch()
        c = self.commander
        self.bus.now = 99.8
        self.refresh()
        c.key(ord("G"))
        for client in c.mode_clients.values():
            self.assertEqual(client.call_async.call_args.args[0].mode, "GUIDED")
        c.key(ord("m"))
        self.assertIsNone(c.start)
        self.bus.now = 100.
        self.refresh()
        for key in "p0.2,0\n":
            c.key(ord(key))
        c.publish_goal()
        self.solve()
        self.assertFalse(c.gate(self.bus.now), list(c.lines()))
        first, second = self.controllers
        self.assertIn("uav1", second.team.stop_plans)
        self.assertEqual(second.team.prediction_stamps["uav1"], 100.)
        self.assertEqual(set(c.controllers["uav2"]["vehicles"]), {"uav2"})
        c.key(ord("m"))
        self.assertEqual(c.start, 100.5)
        self.assertTrue(all(link.mission.pending == 100.5 and not link.enabled for link in self.links))
        self.bus.now += 0.35
        self.refresh()
        self.solve()
        c.check_start()
        self.assertEqual(c.start, 100.5)
        self.assertIn("uav2", first.team.stop_plans)
        self.bus.now = 100.5
        c.check_start()
        for link in self.links:
            link.start_if_due()
            self.assertTrue(link.enabled)
            self.assertEqual(link.last_reason, "tracking")
            self.assertEqual(link.hold_altitude, 2.5)
        c.check_start()
        self.assertIsNone(c.start)
        c.key(32)
        for link in self.links:
            self.assertFalse(link.enabled)
            self.assertEqual(self.bus.sent[f"/{link.vehicle_ns}/cmd_vel"][-1].linear.x, 0.)
        self.bus.now += 0.25
        self.refresh()
        self.solve()
        c.key(ord("m"))
        self.assertIsNotNone(c.start)
        c.key(32)
        self.assertTrue(all(link.mission.pending is None for link in self.links))
        c.key(ord("p"))
        c.key(32)
        self.assertIsNone(c.entry)
        c.key(ord("H"))
        for client in c.mode_clients.values():
            self.assertEqual(client.call_async.call_args.args[0].mode, "LOITER")

    def test_unconfirmed_start_and_manual_override(self):
        self.launch()
        c = self.commander
        c.goal = [0.2, 0.]
        c.publish_goal()
        self.refresh()
        self.solve()
        c.key(ord("m"))
        self.assertIsNotNone(c.start)
        self.links[1].mode = "LOITER"
        self.bus.now += 0.35
        self.links[1].start_if_due()
        self.assertIsNone(self.links[1].mission.pending)
        self.refresh()
        c.check_start()
        self.assertIsNone(c.start)
        self.assertTrue(all(link.mission.pending is None and not link.enabled for link in self.links))
        self.assertEqual(json.loads(self.bus.sent["/swarm/mission_cmd"][-1].data)["cmd"], "STOP")

    def test_missing_trajectory_at_handover(self):
        self.launch()
        c = self.commander
        c.goal = [0.2, 0.]
        c.publish_goal()
        self.refresh()
        self.solve()
        c.request_start()
        self.bus.now += 0.35
        self.refresh()
        self.solve()
        c.check_start()
        self.links[1].trajectory = None
        self.bus.now = 100.5
        for link in self.links:
            link.start_if_due()
        self.assertTrue(self.links[0].enabled)
        self.assertFalse(self.links[1].enabled)
        self.refresh()
        c.check_start()
        self.assertFalse(self.links[0].enabled)
        self.assertIn("unconfirmed", c.notice)
