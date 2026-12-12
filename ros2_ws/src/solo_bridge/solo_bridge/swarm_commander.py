"""One SSH terminal for a P2P fleet. No arming, takeoff or landing commands."""
import curses
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from solo_interfaces.srv import SetMode
from solo_mpc_hardware.core.mission import START_DELAY
from solo_mpc_hardware.ros_utils import MISSION_QOS, arguments, pose_message
from .swarm_gate import airborne, bridge_name, fresh, parse_goal, preflight


def numeric(value):
    return f"{value:.1f}" if type(value) in (float, int) else "-"


class SwarmCommander(Node):
    def __init__(self, args):
        if len(args.names) < 2:
            raise ValueError("swarm_commander requires a multi-UAV fleet")
        super().__init__("swarm_commander")
        self.args = args
        self.links, self.controllers, self.mode_clients = {}, {}, {}
        self.goal = self.entry = self.start = None
        self.notice = "Waiting for fleet"
        self.commands = self.create_publisher(String, "/swarm/mission_cmd", MISSION_QOS)
        self.goal_pub = None
        if args.settings_data["target_mode"] == "ground_truth":
            self.goal_pub = self.create_publisher(PoseStamped, "/target/ground_truth", 10)
            self.create_timer(0.1, self.publish_goal)
        for name in args.names:
            for suffix, records in (("link_status", self.links), ("status", self.controllers)):
                self.create_subscription(String, f"/{name}/mpc/{suffix}",
                                         lambda msg, n=name, r=records: self.update(n, r, msg), 1)
        self.create_timer(0.02, self.check_start)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def update(self, name, records, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, RecursionError):
            return
        if not isinstance(data, dict) or not fresh(data.get("stamp"), self.now(), 1.5):
            return
        if data["stamp"] < records.get(name, {}).get("stamp", 0):
            return
        records[name] = data
        if records is self.links:
            vehicle = bridge_name(data)
            if vehicle and vehicle not in self.mode_clients:
                self.mode_clients[vehicle] = self.create_client(SetMode, f"/{vehicle}/set_mode")

    def publish_goal(self):
        if self.goal is not None:
            point = [*self.goal, self.args.settings_data["target_height"]]
            self.goal_pub.publish(pose_message(point, self.get_clock().now().to_msg()))

    def broadcast(self, cmd, **fields):
        msg = String(data=json.dumps(dict(cmd=cmd, **fields), allow_nan=False))
        for _ in range(3):
            self.commands.publish(msg)

    def stop(self, notice="E-STOP sent"):
        self.entry = self.start = None
        self.broadcast("STOP")
        self.notice = notice

    def mode(self, mode):
        self.stop()
        skipped = []
        for n in self.args.names:
            link = self.links.get(n, {})
            client = self.mode_clients.get(bridge_name(link))
            if (not client or not client.service_is_ready()
                    or (mode == "GUIDED" and not airborne(link, self.now(), self.args.settings_data["state_timeout_sim"]))):
                skipped.append(n)
                continue
            future = client.call_async(SetMode.Request(mode=mode))
            future.add_done_callback(lambda f, name=n: self.mode_done(f, name, mode))
        self.notice = f"STOP + {mode} requested" + (f" | skipped {', '.join(skipped)}" if skipped else "")

    def mode_done(self, future, name, mode):
        try:
            result = future.result()
            if not result.success:
                self.notice = f"{name} {mode} failed: {result.message}"
        except Exception as exc:
            self.notice = f"{name} {mode} failed: {exc}"

    def gate(self, now, pending=None):
        return preflight(self.args, self.links, self.controllers, now, self.goal, pending)

    def request_start(self):
        now = self.now()
        issues = self.gate(now)
        if self.start is not None or issues:
            self.notice = "START blocked | " + ", ".join(f"{n} {r}" for n, r in issues.items())
            return
        self.start = now + START_DELAY
        origin = self.links[self.args.names[0]]["origin_id"]
        self.broadcast("START", t_start=self.start, origin_id=origin)
        self.notice = f"START sent | t_start={self.start:.3f}"

    def check_start(self):
        if self.start is None:
            return
        now = self.now()
        # Leave time for all links to echo t_start before the final gate.
        if self.start - 0.18 <= now < self.start - 0.04:
            problems = self.gate(now, self.start)
            if problems:
                self.stop("START cancelled | " + str(problems))
        elif now >= self.start:
            # Check the handover once. A pilot can take back an individual
            # vehicle afterwards without stopping the rest of the fleet.
            missing = [n for n in self.args.names if self.links[n].get("last_start") != self.start]
            if not missing:
                self.start = None
                self.notice = "START confirmed by all links"
            elif now - self.start > 0.3 or any(self.links[n].get("mission_error") for n in missing):
                self.stop("STOP | START unconfirmed by " + ", ".join(missing))

    def key(self, key):
        if key == 32:
            self.stop()
        elif key == ord("H"):
            self.mode("LOITER")
        elif self.entry is not None:
            if key == 27:
                self.entry = None
            elif key in (curses.KEY_BACKSPACE, 8, 127):
                self.entry = self.entry[:-1]
            elif key in (10, 13, curses.KEY_ENTER):
                try:
                    self.goal = parse_goal(self.entry, self.args.cfg)
                    self.notice = f"World goal {self.goal} m"
                except ValueError:
                    self.notice = "Invalid x,y or outside field | previous goal unchanged"
                self.entry = None
            elif 0 <= key < 128 and chr(key) in "+-0123456789.," and len(self.entry) < 40:
                self.entry += chr(key)
        elif key == ord("G"):
            self.mode("GUIDED")
        elif key == ord("m"):
            self.request_start()
        elif key == ord("p"):
            if self.goal_pub is None:
                self.notice = "Camera mode | use swarm_setpoint.yaml for p"
            elif self.start is not None or any(link.get("enabled") or link.get("t_start")
                                                for link in self.links.values()):
                self.notice = "Press SPACE before changing the goal"
            else:
                self.entry = ""

    def lines(self):
        now = self.now()
        issues = self.gate(now)
        settings = self.args.settings_data
        yield f"SWARM   {settings['target_mode']}   world XY {self.goal or '-'}   |   SPACE E-STOP"
        yield "UAV / bridge   link mode     arm alt   bat   obs   tag origin   leader/slot"
        for n in self.args.names:
            link, ctrl = self.links.get(n, {}), self.controllers.get(n, {})
            live = fresh(link.get("stamp"), now, settings["state_timeout_sim"])
            if not fresh(ctrl.get("stamp"), now, settings["command_timeout_sim"]):
                ctrl = {}
            ok = "OK" if live and link.get("connected") else "LOST"
            tag = "OK" if fresh(ctrl.get("tag_stamp"), now, settings["sensor_timeout_sim"]) else "-"
            obs = "clear" if ctrl.get("obstacle_m") is None else numeric(ctrl["obstacle_m"])
            if not fresh(ctrl.get("scan_stamp"), now, settings["sensor_timeout_sim"]):
                obs = "stale"
            origin = str(link.get("origin_id") or "-")[:7] if link.get("origin_ready") else "wait"
            state = "ON " + str(link.get("reason")) if link.get("enabled") else "off"
            if not live:
                state = "unknown"
            elif link.get("t_start") is not None:
                state = "scheduled"
            label = f"{n}/{bridge_name(link) or '-'}"
            assignment = ctrl.get("assignment") or {}
            slot = assignment.get(n, "-") if isinstance(assignment, dict) else "-"
            arm = ("Y" if link.get("armed") else "N") if live else "?"
            yield (f"{label:14} {ok:4} {link.get('mode') or '-':8} {arm:3} {numeric(link.get('alt')):5} "
                   f"{numeric(link.get('battery')):5} {obs:5} {tag:3} {origin:8} "
                   f"{ctrl.get('leader') or '-'}/{slot}")
            age = numeric(now - link["stamp"]) if link else "-"
            detail = ctrl.get("reason", "no controller")
            if state == "off" or not live:
                detail = issues.get(n, detail)
            if link.get("mission_error") and live:
                detail = f"{detail} | last START: {link['mission_error']}"
            vehicles = ctrl.get("vehicles", {})
            local = vehicles.get(n, {}) if isinstance(vehicles, dict) else {}
            pos = local.get("position") if isinstance(local, dict) else None
            xy = f"{numeric(pos[0])},{numeric(pos[1])}" if isinstance(pos, list) and len(pos) >= 2 else "-"
            yield f"  MPC {state} | {detail} | age {age}s | XY {xy}"
        if self.start is not None:
            yield f"START pending   {max(0., self.start - now):.2f}s"
        elif any(not fresh(self.links.get(n, {}).get("stamp"), now, settings["state_timeout_sim"])
                 for n in self.args.names):
            yield "INCOMPLETE TELEMETRY"
        elif any(link.get("enabled") for link in self.links.values()):
            yield "MISSION ACTIVE" if all(self.links.get(n, {}).get("enabled") for n in self.args.names) else "PARTIAL"
        else:
            yield "ALL READY" if not issues else issues.get("fleet", "START gated")
        yield "G GUIDED + hover   p goal   m START   SPACE STOP   H LOITER   q STOP + quit"
        yield self.notice if self.entry is None else f"World x,y (m) | Enter save, Esc cancel > {self.entry}_"

    def run(self, screen):
        screen.nodelay(True)
        curses.set_escdelay(25)
        green = curses.A_BOLD
        if curses.has_colors():
            curses.init_pair(1, curses.COLOR_GREEN, curses.COLOR_BLACK)
            green |= curses.color_pair(1)
        next_frame = 0
        while rclpy.ok():
            key = screen.getch()
            if key == ord("q"):
                return
            if key >= 0:
                self.key(key)
            rclpy.spin_once(self, timeout_sec=0.01)
            if time.monotonic() >= next_frame:
                next_frame = time.monotonic() + 0.1
                screen.erase()
                height, width = screen.getmaxyx()
                for row, line in enumerate(self.lines()):
                    if row < height and width > 1:
                        style = green if line == "ALL READY" else curses.A_BOLD if row == 0 else 0
                        screen.addnstr(row, 0, line, width - 1, style)
                screen.refresh()


def main():
    args, ros = arguments("Swarm status, shared setpoint and mission control")
    rclpy.init(args=ros, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SwarmCommander(args)
        curses.wrapper(node.run)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.commands.wait_for_all_acked(rclpy.duration.Duration(seconds=0.3))
            node.destroy_node()
        rclpy.shutdown()
