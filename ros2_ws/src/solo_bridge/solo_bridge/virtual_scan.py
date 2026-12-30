"""Virtual obstacles for real flights: a LaserScan of imaginary poles on /<vehicle>/scan_virtual.

    bash scripts/mpc_pi.sh start track virtual 3,-0.85 6,0.85,0.2     # forward,right[,radius] in m

The controller reads this scan INSTEAD of the LD19 (mpc_track.launch.py virtual_obstacles:=...),
so the MPC avoids the poles and NOTHING real: clear field only. It exercises planning and
control, not the lidar.

The poles stand relative to the drone when MPC was enabled (key m), forward = its nose at that
moment, and stay fixed in the world until MPC is enabled again. (Not the takeoff nose, world +y: on
2026-12-30 the compass heading still drifted on the ground after the start and was 20-29 deg off.)
Before that the scan is empty. RUN_DIR/virtual_obstacles.jsonl records where they stood and the
closest approach of each MPC run.
"""

import argparse
import json
import math
import time

import numpy as np

RAYS = 450                      # LD19-like: 0.8 deg steps over 360 deg
RANGE_MAX = 12.0
DEFAULT_RADIUS = 0.15
MIN_START_GAP = 1.0             # m from the enable point to a pole's surface


def parse_poles(text):
    """'fwd,right[,radius]/fwd,right[,radius]' -> [[fwd, right, radius], ...]"""
    poles = []
    for item in text.split('/'):
        v = [float(x) for x in item.split(',')]
        if len(v) == 2:
            v.append(DEFAULT_RADIUS)
        if len(v) != 3 or not np.isfinite(v).all() or not 0.05 <= v[2] <= 2.0:
            raise ValueError(f"pole '{item}': expected forward,right[,radius 0.05-2.0] in metres")
        if math.hypot(v[0], v[1]) - v[2] < MIN_START_GAP:
            raise ValueError(f"pole '{item}': less than {MIN_START_GAP} m from where MPC is enabled")
        poles.append(v)
    return poles


def place_poles(position, yaw, poles):
    """[[fwd, right, radius], ...] seen from world xy `position`, nose at `yaw` (rad CCW from
    world +x) -> [[x, y, radius], ...] in the world."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [[float(position[0] + f * c + r * s), float(position[1] + f * s - r * c), radius]
            for f, r, radius in poles]


def pole_ranges(position, laser_yaw, poles, rays=RAYS, range_max=RANGE_MAX):
    """Ranges of a level scan at world xy `position`; poles = [[x, y, radius], ...] in the world.
    +inf = nothing within range_max. Inside a pole: 0.31 m all around (just above scan_min_range)."""
    out = np.full(rays, np.inf)
    th = laser_yaw + np.arange(rays) * 2 * math.pi / rays
    d = np.stack([np.cos(th), np.sin(th)], axis=1)
    for x, y, r in poles:
        rel = np.array([x, y]) - np.asarray(position, float)[:2]
        gap2 = rel @ rel - r * r
        if gap2 <= 0:
            return np.full(rays, 0.31)
        along = d @ rel
        disc = along ** 2 - gap2
        hit = (disc >= 0) & (along > 0)
        out[hit] = np.minimum(out[hit], along[hit] - np.sqrt(disc[hit]))
    out[out >= range_max] = np.inf
    return out


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import LaserScan
    from solo_mpc_hardware.settings import read_settings
    from std_msgs.msg import String
    import sys

    parser = argparse.ArgumentParser()
    parser.add_argument('--poles', required=True, type=parse_poles)
    parser.add_argument('--settings', required=True)
    parser.add_argument('--frame', required=True)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--uav', default='uav1')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    class VirtualScan(Node):
        def __init__(self):
            super().__init__('virtual_scan')
            # same mount as the controller applies to the scan
            self.mount_yaw = float(read_settings(args.settings).get('lidar_mount', {}).get('yaw', 0.0))
            self.pose = None
            self.poles = []                 # world, set when MPC is enabled
            self.enabled = False
            self.closest = math.inf
            self.log = open(f'{args.run_dir}/virtual_obstacles.jsonl', 'a', buffering=1)
            self.pub = self.create_publisher(LaserScan, 'scan_virtual', 10)
            self.create_subscription(PoseStamped, f'/{args.uav}/mpc/pose', self.on_pose, qos_profile_sensor_data)
            self.create_subscription(String, '/mpc/link_status', self.on_status, 10)
            self.create_timer(0.1, self.tick)
            self.get_logger().warn(f'virtual_scan: {len(args.poles)} VIRTUAL poles {args.poles} (forward, right, '
                                   'radius from where MPC is enabled) - the LD19 is ignored, nothing real is avoided')

        def record(self, event, **fields):
            self.log.write(json.dumps({'wall': time.time(), 'event': event, **fields}) + '\n')

        def on_pose(self, msg):
            p, q = msg.pose.position, msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            self.pose = (np.array([p.x, p.y]), yaw, msg.header.stamp)
            if self.enabled and self.poles:
                self.closest = min(self.closest, min(math.hypot(x - p.x, y - p.y) - r for x, y, r in self.poles))

        def on_status(self, msg):
            enabled = bool(json.loads(msg.data).get('enabled'))
            if enabled and not self.enabled and self.pose is not None:
                (x, y), yaw, _ = self.pose
                self.closest, self.poles = math.inf, place_poles((x, y), yaw, args.poles)
                self.record('placed', enable_point=[float(x), float(y)], nose_deg=math.degrees(yaw),
                            poles_world=self.poles)
                self.get_logger().info(f'virtual poles placed at world {np.round(self.poles, 2).tolist()}')
            elif self.enabled and not enabled and self.poles:
                self.record('mpc_off', closest_surface_distance=self.closest if math.isfinite(self.closest) else None)
                self.get_logger().info(f'MPC off; closest approach to a virtual pole {self.closest:.2f} m')
            self.enabled = enabled and self.pose is not None

        def tick(self):
            msg = LaserScan()
            msg.header.frame_id = args.frame
            msg.angle_increment = 2 * math.pi / RAYS
            msg.angle_max = msg.angle_increment * (RAYS - 1)
            msg.scan_time = 0.1
            msg.range_min, msg.range_max = 0.02, RANGE_MAX
            if self.pose is None:
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.ranges = [math.inf] * RAYS
            else:
                # stamped with the pose it was computed from: the controller looks that pose up again
                xy, yaw, msg.header.stamp = self.pose
                msg.ranges = pole_ranges(xy, yaw + self.mount_yaw, self.poles).tolist()
            self.pub.publish(msg)

    rclpy.init()
    node = VirtualScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()
