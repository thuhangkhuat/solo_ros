"""Stand-in for the LD19 when it is broken or absent: an empty LaserScan (every ray
"no return", like an open field) on /<vehicle>/scan_free at 10 Hz.

The MPC controller then sees free space all around, so it plans and tracks but avoids
NOTHING. Only for tracking tests in a clear field: mpc_pi.sh start track nolidar
(mpc_track.launch.py no_lidar:=true remaps the controller's scan to this topic).
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

RAYS = 450                      # LD19-like: 0.8 deg steps over 360 deg


class FreeScan(Node):
    def __init__(self):
        super().__init__('free_scan')
        self.pub = self.create_publisher(LaserScan, 'scan_free', 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().warn('free_scan: NO LIDAR - publishing empty scans, obstacle avoidance is OFF')

    def tick(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_laser'
        msg.angle_min = 0.0
        msg.angle_increment = 2 * math.pi / RAYS
        msg.angle_max = msg.angle_increment * (RAYS - 1)
        msg.scan_time = 0.1
        msg.range_min = 0.02
        msg.range_max = 12.0
        msg.ranges = [math.inf] * RAYS          # +inf = observed, nothing within range_max
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FreeScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
