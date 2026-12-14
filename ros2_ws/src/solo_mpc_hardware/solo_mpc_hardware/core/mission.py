"""Volatile swarm commands. Times are seconds on the synchronized ROS clock."""
import json
import math

from .origin import number


START_DELAY = 0.5


class Mission:
    def __init__(self):
        self.pending = None
        self.last_issue = -math.inf

    def receive(self, text, now, origin_id):
        try:
            command = json.loads(text)
        except (ValueError, RecursionError):
            return None
        if not isinstance(command, dict):
            return None
        if command.get("cmd") == "STOP":
            # Stop even with a mismatched origin or clock. A delayed START
            # sent before the stop must never reactivate the vehicle.
            self.pending = None
            self.last_issue = max(self.last_issue, now)
            return "STOP"
        start = command.get("t_start")
        if (command.get("cmd") != "START" or not number(start)
                or not now < start <= now + START_DELAY + 0.05
                or not origin_id or command.get("origin_id", origin_id) != origin_id):
            return None
        issued = start - START_DELAY
        if issued <= self.last_issue or self.pending is not None:
            return None
        self.last_issue = issued
        self.pending = start
        return "START"
