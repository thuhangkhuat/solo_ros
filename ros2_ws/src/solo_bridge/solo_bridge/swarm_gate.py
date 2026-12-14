"""Checks shared by the swarm dashboard and the START key."""
import math
import re


def fresh(stamp, now, timeout):
    return type(stamp) in (int, float) and -0.01 <= now - stamp <= timeout


def bridge_name(link):
    vehicle = link.get("vehicle")
    return vehicle if isinstance(vehicle, str) and re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", vehicle) else None


def parse_goal(text, cfg):
    x, y = map(float, text.split(","))
    xmin, ymin, xmax, ymax = cfg["WORLD_BOUNDS"]
    margin = cfg["GOAL_CLAMP_MARGIN"] + cfg["ROBOT_RADIUS"]
    if not (xmin + margin <= x <= xmax - margin and ymin + margin <= y <= ymax - margin):
        raise ValueError("outside field")
    return [x, y]


def airborne(link, now, timeout):
    alt = link.get("alt")
    return (fresh(link.get("stamp"), now, timeout) and link.get("connected") is True
            and link.get("armed") is True and type(alt) in (int, float) and math.isfinite(alt) and alt >= 0.5)


def preflight(args, links, controllers, now, goal, pending=None):
    settings = args.settings_data
    camera = settings["target_mode"] == "camera"
    issues = {}
    origins, vehicles = set(), set()
    tag = False
    for name in args.names:
        link = links.get(name, {})
        ctrl = controllers.get(name, {})
        vehicle = bridge_name(link)
        origin = link.get("origin_id")
        if not fresh(link.get("stamp"), now, settings["state_timeout_sim"]) or link.get("connected") is not True:
            issues[name] = "link lost"
        elif not vehicle or vehicle in vehicles:
            issues[name] = "invalid/duplicate bridge"
        elif not isinstance(origin, str) or not origin or link.get("origin_ready") is not True:
            issues[name] = "origin pending"
        elif not airborne(link, now, settings["state_timeout_sim"]) or link.get("mode") != "GUIDED":
            issues[name] = "need armed GUIDED, alt >= 0.5"
        elif link.get("enable_problem") or "enable_problem" not in link:
            issues[name] = link.get("enable_problem") or "link not ready"
        elif link.get("enabled") is not False or link.get("t_start") != pending:
            issues[name] = "MPC active / schedule mismatch"
        elif not fresh(ctrl.get("stamp"), now, settings["command_timeout_sim"]):
            issues[name] = "stale controller"
        elif (ctrl.get("local_uav") != name or ctrl.get("fleet") != args.names
              or ctrl.get("target_mode") != settings["target_mode"]):
            issues[name] = "wrong fleet/target mode"
        elif not fresh(ctrl.get("scan_stamp"), now, settings["sensor_timeout_sim"]):
            issues[name] = "no fresh LiDAR"
        elif ctrl.get("reason") != "ready":
            issues[name] = ctrl.get("reason") or "MPC not ready"
        elif ctrl.get("target_input_fresh") is not True:
            issues[name] = "stale target"
        elif not camera and (goal is None or ctrl.get("goal") != goal):
            issues[name] = "waiting for world goal"
        elif not fresh(link.get("trajectory_stamp"), now, settings["command_timeout_sim"]):
            issues[name] = "no trajectory at link"
        if isinstance(origin, str):
            origins.add(origin)
        vehicles.add(vehicle)
        tag |= fresh(ctrl.get("tag_stamp"), now, settings["sensor_timeout_sim"])
    if len(origins) > 1:
        issues["fleet"] = "origin mismatch"
    elif camera and not tag:
        issues["fleet"] = "no fresh AprilTag"
    elif not camera and goal is None:
        issues["fleet"] = "enter world x,y with p"
    return issues
