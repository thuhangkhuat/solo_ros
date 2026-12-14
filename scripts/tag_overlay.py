#!/usr/bin/env python3
"""Laptop-side camera view with the AprilTag detections drawn on it (run by view_laptop.sh).

Subscribes to the Pi's JPEG stream, camera_info and detections, publishes
/<vehicle>/camera/image_laptop for RViz. Nothing runs on the Pi: only the JPEG (already sent)
and the small detections topic cross the Wi-Fi.

The Pi detects tags on image_rect, so the JPEG (image_raw) is rectified here with the same
camera_info; the corners then land on the tags. Each frame waits for the detections with the
same stamp (~0.1 s); if none arrive within MAX_WAIT (apriltag not running), it is shown
without overlay and the banner says so.

    /usr/bin/python3 scripts/tag_overlay.py [vehicle]      # after: source scripts/laptop_ros.sh
"""
import sys
from collections import deque

import cv2
import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

MAX_WAIT = 0.5      # s of image stamp time to wait for the matching detections
GREEN, RED, YELLOW = (0, 220, 0), (0, 0, 255), (0, 220, 255)


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TagOverlay(Node):
    def __init__(self, vehicle):
        super().__init__('tag_overlay')
        cam = f'/{vehicle}/camera'
        self.pub = self.create_publisher(Image, f'{cam}/image_laptop', 2)
        self.create_subscription(CompressedImage, f'{cam}/image_raw/compressed',
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, f'{cam}/camera_info',
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, f'{cam}/detections',
                                 self.on_detections, qos_profile_sensor_data)
        self.maps = None            # rectification maps from camera_info
        self.size = None
        self.frames = deque()       # (stamp, header, rectified bgr) waiting for detections
        self.have_detections = False

    def on_info(self, msg):
        size = (msg.width, msg.height)
        if self.maps is not None and size == self.size:
            return
        K = np.array(msg.k).reshape(3, 3)
        D = np.array(msg.d)
        R = np.array(msg.r).reshape(3, 3)
        P = np.array(msg.p).reshape(3, 4)[:, :3]
        self.maps = cv2.initUndistortRectifyMap(K, D, R, P, size, cv2.CV_16SC2)
        self.size = size

    def on_image(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if self.maps is not None and (img.shape[1], img.shape[0]) == self.size:
            img = cv2.remap(img, *self.maps, cv2.INTER_LINEAR)
        t = stamp(msg)
        self.frames.append((t, msg.header, img))
        # Frames whose detections never came (apriltag down, message lost)
        while self.frames and t - self.frames[0][0] > MAX_WAIT:
            _, header, old = self.frames.popleft()
            self.banner(old, 'NO DETECTIONS TOPIC' if not self.have_detections else 'TAG -', RED)
            self.publish(header, old)

    def on_detections(self, msg):
        self.have_detections = True
        t = stamp(msg)
        while self.frames and self.frames[0][0] < t - 1e-3:
            _, header, old = self.frames.popleft()    # older frame, its detections were lost
            self.publish(header, old)
        if not self.frames or abs(self.frames[0][0] - t) > 1e-3:
            return
        _, header, img = self.frames.popleft()
        ids = []
        for d in msg.detections:
            ids.append(d.id)
            pts = np.array([[c.x, c.y] for c in d.corners], np.int32)
            cv2.polylines(img, [pts], True, GREEN, 2)
            cv2.circle(img, tuple(pts[0]), 4, YELLOW, -1)     # corner 0
            cx, cy = int(d.centre.x), int(d.centre.y)
            cv2.putText(img, str(d.id), (cx - 8, cy + 8), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, str(d.id), (cx - 8, cy + 8), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, YELLOW, 2, cv2.LINE_AA)
        if ids:
            self.banner(img, 'TAG ids=' + ','.join(map(str, sorted(ids))), GREEN)
        else:
            self.banner(img, 'TAG -', RED)
        self.publish(header, img)

    @staticmethod
    def banner(img, text, colour):
        cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, 2, cv2.LINE_AA)

    def publish(self, header, img):
        out = Image(header=header, height=img.shape[0], width=img.shape[1],
                    encoding='bgr8', is_bigendian=0, step=img.shape[1] * 3)
        out.data = img.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = TagOverlay(sys.argv[1] if len(sys.argv) > 1 else 'solo3')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
