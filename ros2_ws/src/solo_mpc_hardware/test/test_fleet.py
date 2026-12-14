"""Namespace contract, runnable without ROS."""
import runpy
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from solo_mpc_hardware.fleet import fleet_names, mpc_prefix, select_uav, vehicle_status

ROOT = Path(__file__).resolve().parents[1]


class FleetTest(unittest.TestCase):
    def test_single(self):
        names = ["blue"]
        self.assertEqual(select_uav(names, ""), "blue")
        self.assertEqual(mpc_prefix(names, "blue"), "/mpc")
        with self.assertRaises(ValueError):
            select_uav(names, "red")

    def test_multi(self):
        names = ["red", "blue"]
        for invalid in ("", None, "green"):
            with self.assertRaises(ValueError):
                select_uav(names, invalid)
        self.assertEqual(select_uav(names, "blue"), "blue")
        self.assertEqual(mpc_prefix(names, "blue"), "/blue/mpc")

    def test_status_does_not_change_fleet_log(self):
        record = {"leader": "red", "vehicles": {"red": {}, "blue": {"armed": True}}}
        self.assertEqual(vehicle_status(record, "blue"),
                         {"leader": "red", "vehicles": {"blue": {"armed": True}}})
        self.assertEqual(vehicle_status(record, "green")["vehicles"], {})
        self.assertEqual(len(record["vehicles"]), 2)

    def test_launch_routes_local_nodes_and_scan(self):
        bridge = ROOT.parent / "solo_bridge" / "launch"
        modules = {name: MagicMock() for name in (
            "ament_index_python.packages", "launch", "launch.actions",
            "launch.substitutions", "launch_ros.actions")}
        modules["launch_ros.actions"].Node.side_effect = lambda **kwargs: kwargs
        modules["launch.substitutions"].LaunchConfiguration.side_effect = (
            lambda key: MagicMock(perform=lambda context: context[key]))
        with patch.dict("sys.modules", modules):
            for path in (ROOT / "launch/solo.launch.py", bridge / "mpc_track.launch.py",
                         bridge / "mpc_setpoint.launch.py"):
                nodes = runpy.run_path(str(path))["nodes"]
                for fleet, requested in (("solo.yaml", ""), ("swarm_fleet.yaml", "uav2")):
                    config = ROOT / "config" / fleet
                    name = requested or fleet_names(config)[0]
                    context = dict(fleet=str(config), settings="settings", scenario="field",
                                   run_dir=str(ROOT), scan_topic="/solo3/scan", uav_name=requested)
                    if path.name == "mpc_setpoint.launch.py" and requested:
                        with self.assertRaisesRegex(ValueError, "single-UAV"):
                            nodes(context)
                        continue
                    controller, *local = nodes(context)
                    if requested:
                        self.assertEqual(controller["arguments"][-2:], ["--local-uav", name])
                    else:
                        self.assertNotIn("--local-uav", controller["arguments"])
                    self.assertEqual(controller["remappings"], [(f"/{name}/scan", "/solo3/scan")])
                    for node in local:
                        self.assertEqual(node["arguments"][-2:], ["--uav", name])
