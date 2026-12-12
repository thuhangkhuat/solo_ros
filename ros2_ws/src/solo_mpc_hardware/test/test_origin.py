"""Run with python -m unittest discover -s test -p test_origin.py, no ROS needed."""
import json
import unittest
from pathlib import Path

import yaml

from solo_mpc_hardware.core.origin import OriginConfig, OriginCoordinator
from solo_mpc_hardware.core.solo_link import LocalFrame
from solo_mpc_hardware.settings import load_settings, read_settings

CONFIG = Path(__file__).resolve().parents[1] / "config"


class OriginTest(unittest.TestCase):
    def setUp(self):
        self.names = ["uav1", "uav2"]
        self.cfg = OriginConfig(self.names, {}, {"origin_samples": 2})
        self.c = OriginCoordinator(self.cfg, 1.5)

    def send(self, i, t, **kw):
        data = dict(disarmed=True, fix_stamp=t, lat=10.0, lon=106.0,
                    boot=f"boot{i}", vehicle=f"solo{i}")
        return self.c.update(f"uav{i}", {**data, **kw}, t)

    def test_average_only_distinct_source_fixes_and_ack(self):
        self.send(1, 1, lat=20)
        self.send(2, 1, lat=30)
        self.assertIsNone(self.send(1, 2))
        self.assertIsNone(self.send(1, 2))
        self.send(2, 2, lat=30)
        proposal = json.loads(json.dumps(self.send(1, 3, lat=10.00002)))
        self.assertAlmostEqual(proposal["origin_lat"], 10.00001)
        self.assertFalse(proposal["ready"])
        self.assertTrue(self.cfg.accepts(proposal, "uav2", "boot2"))
        self.assertFalse(self.cfg.accepts(proposal, "uav2", "restarted"))
        for change in [dict(field_yaw_deg=90), dict(origin_lat=float("nan")), dict(members={})]:
            self.assertFalse(self.cfg.accepts({**proposal, **change}, "uav1", "boot1"))
        self.assertIsNone(self.send(1, 3, origin_id=proposal["id"]))
        self.assertIsNone(self.send(2, 3, origin_id="wrong"))
        ready = self.send(2, 3, origin_id=proposal["id"])
        self.assertEqual(ready, dict(proposal, ready=True))
        self.send(1, 4, lat=40, disarmed=False)
        self.assertEqual(self.c.origin, ready)

    def test_interruptions_discard_partial_average(self):
        for problem in [dict(disarmed=False), dict(fix_stamp=-1), dict(lon=181),
                        dict(vehicle="solo1"), dict(boot="restart")]:
            self.setUp()
            self.send(2, 1)
            self.send(1, 1, lat=50)
            self.send(2, 1.1, **problem)
            self.send(2, 1.2)
            self.assertIsNone(self.send(1, 1.3))
            self.assertEqual(self.send(1, 1.4)["origin_lat"], 10)

    def test_missing_peer_timeout(self):
        self.send(2, 1)
        self.send(1, 1)
        self.assertIsNone(self.send(1, 5))
        self.send(2, 5)
        self.assertIsNone(self.send(1, 5.1))

    def test_retry_only_for_fresh_disarmed_session(self):
        self.send(2, 1)
        self.send(1, 1)
        self.send(1, 1.2)
        self.assertTrue(self.c.pending(1.3))
        self.assertFalse(self.c.pending(5))
        self.send(2, 1.3, disarmed=False)
        self.assertFalse(self.c.pending(1.3))
        self.send(2, 1.4, boot="new")
        self.assertFalse(self.c.pending(1.4))

    def test_fixed_still_requires_fleet_disarmed(self):
        cfg = OriginConfig(self.names, dict(origin_mode="fixed", origin_lat=11,
                                            origin_lon=105, field_yaw_deg=90), {})
        self.c = OriginCoordinator(cfg, 1.5)
        self.send(1, 1, disarmed=False)
        self.assertIsNone(self.send(2, 1))
        msg = self.send(1, 1.1)
        self.assertEqual((msg["origin_lat"], msg["origin_lon"], msg["field_yaw_deg"]), (11, 105, 90))
        self.assertTrue(cfg.accepts(msg, "uav1", "boot1"))
        self.assertFalse(cfg.accepts(dict(msg, origin_lat=12), "uav1", "boot1"))

    def test_bad_config(self):
        for bad in [dict(origin_mode="fixed"), dict(origin_mode="other"), dict(origin_uav="unknown"),
                    dict(field_yaw_deg="takeoff_heading"), dict(field_yaw_deg=float("inf")),
                    dict(origin_mode="fixed", origin_lon=False, origin_lat=10)]:
            with self.assertRaises(ValueError):
                OriginConfig(self.names, bad, {})

    def test_shipped_configs(self):
        fleet = yaml.safe_load((CONFIG / "swarm_fleet.yaml").read_text())
        names = [u["name"] for u in fleet["uavs"]]
        for file in ["swarm_field.yaml", "field.yaml"]:
            field, settings, _ = load_settings(CONFIG / file, CONFIG / "solo.yaml")
            cfg = OriginConfig(names, field, settings["solo_link"])
            self.assertEqual((cfg.mode, cfg.source, cfg.samples, cfg.yaw), ("from_uav", "uav1", 200, 0))
        for test in ["setpoint", "track", "track_2m"]:
            settings = read_settings(CONFIG.parents[1] / "solo_bridge/config" / f"mpc_{test}.yaml")
            self.assertTrue(settings["solo_link"]["single_takeoff_frame"])

    def test_relative_position(self):
        frame = LocalFrame(10, 106, (0, 0))
        self.assertEqual(frame.position(10, 106).tolist(), [0, 0])
        self.assertAlmostEqual(frame.position(10, 106.00009121)[0], 10, places=2)
