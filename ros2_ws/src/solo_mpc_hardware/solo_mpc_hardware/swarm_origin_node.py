"""Laptop-side origin coordinator. No flight commands."""
import json
import time

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .core.origin import OriginConfig, OriginCoordinator
from .ros_utils import run_node


ORIGIN_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SwarmOrigin(Node):
    def __init__(self, args):
        super().__init__("swarm_origin")
        link = args.settings_data.get("solo_link", {})
        if len(args.names) < 2:
            raise ValueError("swarm_origin requires a multi-UAV fleet")
        config = OriginConfig(args.names, args.scenario_data, link)
        self.coordinator = OriginCoordinator(config, link.get("link_timeout_wall", 1.5))
        self.pub = self.create_publisher(String, "/swarm/origin", ORIGIN_QOS)
        self.create_timer(1.0, self.repeat_pending)
        for name in args.names:
            self.create_subscription(String, f"/{name}/mpc/link_status",
                                     lambda msg, n=name: self.status(n, msg), 10)
        self.get_logger().info(f"Waiting for DISARM and fresh fixes from {args.names}, mode={config.mode}")

    def repeat_pending(self):
        c = self.coordinator
        if c.pending(time.time()):
            self.pub.publish(String(data=json.dumps(c.origin, allow_nan=False)))

    def status(self, name, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        origin = self.coordinator.update(name, data, time.time())
        if origin:
            self.pub.publish(String(data=json.dumps(origin, allow_nan=False)))
            self.get_logger().info(f"Published /swarm/origin {origin}")


def main():
    run_node(SwarmOrigin, "Latch the shared world origin before arming")
