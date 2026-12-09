#!/usr/bin/env python3
"""Print the health of the LD19 and C270 + AprilTag pipeline once per second.

    ros2 launch solo_bridge sensors.launch.py     # drivers
    ros2 run solo_bridge sensor_monitor            # this node

Reads:  /<vehicle>/scan (LaserScan), /<vehicle>/camera/camera_info (one per image,
        cheaper than the image itself), /<vehicle>/camera/detections (apriltag_msgs),
        TF <vehicle>/base_link -> <vehicle>/tag36h11:<id>. vehicle = $SOLO_NAME, else solo3.
Shows:  LiDAR rate, valid-return fraction, nearest obstacle and its side;
        camera rate and resolution; each detected tag and its position in base_link.
"""
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_ros import Buffer, TransformListener

from .sensor_summary import LaserYaw, Rate, closest_obstacle, direction, valid_fraction

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:          # detector not installed: LiDAR/camera checks still work
    AprilTagDetectionArray = None


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')
        dp = self.declare_parameter
        self.min_range = float(dp('scan_min_range', 0.3).value)
        v = dp('vehicle', os.environ.get('SOLO_NAME', 'solo3')).value.strip('/')
        self.vehicle = v
        self.base_frame = dp('base_frame', f'{v}/base_link').value

        self.scan = self.info = self.detections = None
        self.scan_rate, self.cam_rate, self.det_rate = Rate(), Rate(), Rate()
        self.last_tag_time = None

        self.create_subscription(LaserScan, f'/{v}/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, f'/{v}/camera/camera_info', self.on_info, qos_profile_sensor_data)
        if AprilTagDetectionArray is not None:
            self.create_subscription(AprilTagDetectionArray, f'/{v}/camera/detections', self.on_det,
                                     qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.laser_yaw = LaserYaw(self.tf_buffer, self.base_frame)
        self.create_timer(1.0, self.report)

    def on_scan(self, msg):
        self.scan = msg
        self.scan_rate.tick()

    def on_info(self, msg):
        self.info = msg
        self.cam_rate.tick()

    def on_det(self, msg):
        self.detections = msg
        self.det_rate.tick()
        if msg.detections:
            self.last_tag_time = self.get_clock().now()

    def tag_position(self, det):
        frame = f'{self.vehicle}/tag36h11:{det.id}'   # tag.frames set in camera.launch.py
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
        except Exception:
            return None
        p = t.transform.translation
        return p.x, p.y, p.z

    def report(self):
        lines = []
        # ---- LiDAR
        if self.scan is None or self.scan_rate.age() > 1.0:
            lines.append(f'[LiDAR ] NO DATA on /{self.vehicle}/scan - ld19 running? /dev/ld19 present?')
        else:
            s = self.scan
            near = closest_obstacle(s, self.min_range)
            yaw = self.laser_yaw.get(s.header.frame_id)
            if near is None:
                near_txt = 'no return (open space)'
            elif yaw is None:
                near_txt = f'closest {near[0]:.2f} m @ {math.degrees(near[1]):+.0f} deg (LiDAR frame, no TF yet)'
            else:
                ang = math.atan2(math.sin(near[1] + yaw), math.cos(near[1] + yaw))
                near_txt = f'closest {near[0]:.2f} m @ {math.degrees(ang):+.0f} deg from nose ({direction(ang)})'
            lines.append(f'[LiDAR ] {self.scan_rate.hz():4.1f} Hz  {len(s.ranges)} rays  '
                         f'valid {100 * valid_fraction(s, self.min_range):3.0f}%  {near_txt}')
        # ---- Camera
        if self.info is None or self.cam_rate.age() > 1.0:
            lines.append(f'[Camera] NO DATA on /{self.vehicle}/camera/camera_info - camera.launch.py running? /dev/c270?')
        else:
            lines.append(f'[Camera] {self.cam_rate.hz():4.1f} Hz  {self.info.width}x{self.info.height}')
        # ---- AprilTag
        if AprilTagDetectionArray is None:
            lines.append('[Tag   ] apriltag_msgs not installed')
        elif self.detections is None or self.det_rate.age() > 1.0:
            lines.append(f'[Tag   ] detector silent (no /{self.vehicle}/camera/detections)')
        elif self.detections.detections:
            for d in self.detections.detections:
                pos = self.tag_position(d)
                where = ('TF not available' if pos is None else
                         f'x={pos[0]:+.2f} y={pos[1]:+.2f} z={pos[2]:+.2f} m in {self.base_frame}')
                lines.append(f'[Tag   ] id {d.id}  margin {d.decision_margin:.0f}  '
                             f'px ({d.centre.x:.0f},{d.centre.y:.0f})  {where}')
        else:
            since = ('never' if self.last_tag_time is None else
                     f'last seen {(self.get_clock().now() - self.last_tag_time).nanoseconds * 1e-9:.1f} s ago')
            lines.append(f'[Tag   ] detector {self.det_rate.hz():4.1f} Hz, no tag in view ({since})')
        print('\n'.join(lines) + '\n', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
