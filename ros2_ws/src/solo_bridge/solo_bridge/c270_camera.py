#!/usr/bin/env python3
"""C270 driver through OpenCV with a real frame-rate setting (default 10 Hz).

v4l2_camera 0.6.2 (Humble) has no frame-rate parameter and the UVC driver resets
the rate to 30 fps whenever the format is set, so the rate is chosen here with
CAP_PROP_FPS after the format. Capturing at 10 Hz (not dropping frames later)
saves the YUYV conversion, rectification and AprilTag work for 2 of 3 frames.

Publishes (namespace /camera via the launch file):
  image_raw             sensor_msgs/Image (bgr8, no colour conversion needed)
  image_raw/compressed  sensor_msgs/CompressedImage (JPEG, only while subscribed; for Wi-Fi/RViz)
  camera_info           sensor_msgs/CameraInfo from camera_info_url (calibration yaml)

For calibration use the v4l2 driver instead (camera.launch.py driver:=v4l2): its
set_camera_info service lets the calibrator COMMIT to the yaml.
"""
import fcntl
import os
import struct
import threading

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


V4L2_CID_EXPOSURE_AUTO_PRIORITY = 0x009a0903   # "exposure_dynamic_framerate"
VIDIOC_S_CTRL = 0xC008561C                      # _IOWR('V', 28, struct v4l2_control)


def set_v4l2_control(device, cid, value):
    """Set one V4L2 control on a second handle (allowed while OpenCV streams)."""
    fd = os.open(device, os.O_RDWR)
    try:
        fcntl.ioctl(fd, VIDIOC_S_CTRL, struct.pack('Ii', cid, value))
    finally:
        os.close(fd)


def load_camera_info(url):
    path = url[len('file://'):] if url.startswith('file://') else url
    with open(path) as f:
        c = yaml.safe_load(f)
    info = CameraInfo()
    info.width, info.height = int(c['image_width']), int(c['image_height'])
    info.distortion_model = c['distortion_model']
    info.d = [float(x) for x in c['distortion_coefficients']['data']]
    info.k = [float(x) for x in c['camera_matrix']['data']]
    info.r = [float(x) for x in c['rectification_matrix']['data']]
    info.p = [float(x) for x in c['projection_matrix']['data']]
    return info


class C270Camera(Node):
    def __init__(self):
        super().__init__('c270_camera')
        dp = self.declare_parameter
        self.device = dp('video_device', '/dev/c270').value
        self.width = int(dp('width', 640).value)
        self.height = int(dp('height', 480).value)
        self.fps = float(dp('fps', 10.0).value)
        self.frame_id = dp('camera_frame_id', 'camera_optical').value
        self.jpeg_quality = int(dp('jpeg_quality', 80).value)
        # True lets the C270 lengthen exposure in dim light and drop below fps (6.5 Hz indoors)
        self.dynamic_framerate = bool(dp('exposure_dynamic_framerate', False).value)
        url = dp('camera_info_url', '').value

        self.info = None
        if url:
            try:
                self.info = load_camera_info(url)
                if (self.info.width, self.info.height) != (self.width, self.height):
                    self.get_logger().warn(f'calibration is {self.info.width}x{self.info.height}, '
                                           f'capturing {self.width}x{self.height}')
            except (OSError, KeyError, yaml.YAMLError) as e:
                self.get_logger().error(f'cannot read {url}: {e} - publishing no camera_info')

        # Reliable depth 1: matches both reliable and best-effort subscribers
        qos = QoSProfile(depth=1)
        self.pub_img = self.create_publisher(Image, 'image_raw', qos)
        self.pub_jpg = self.create_publisher(CompressedImage, 'image_raw/compressed', qos)
        self.pub_info = self.create_publisher(CameraInfo, 'camera_info', qos)
        self.bridge = CvBridge()
        self.running = True
        self.cap = None
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)          # after the format: UVC resets it on S_FMT
        # 2 buffers: low latency. With 1 the camera fills it while we hold it and every
        # other frame is lost (10 fps requested -> 5 delivered)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        try:
            set_v4l2_control(self.device, V4L2_CID_EXPOSURE_AUTO_PRIORITY, int(self.dynamic_framerate))
        except OSError as e:
            self.get_logger().warn(f'cannot set exposure_dynamic_framerate: {e}')
        self.get_logger().info(
            f'{self.device}: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} @ {cap.get(cv2.CAP_PROP_FPS):.0f} fps requested '
            f'{self.fps:.0f}')
        return cap

    def loop(self):
        while self.running and rclpy.ok():
            if self.cap is None:
                self.cap = self.open()
                if self.cap is None:
                    self.get_logger().warn(f'cannot open {self.device}, retrying',
                                           throttle_duration_sec=5.0)
                    threading.Event().wait(2.0)
                    continue
            ok, frame = self.cap.read()               # blocks until the next frame
            if not ok:
                self.get_logger().warn('frame grab failed - reopening camera')
                self.cap.release()
                self.cap = None
                threading.Event().wait(1.0)
                continue
            try:
                self.publish(frame)
            except Exception:
                if self.running and rclpy.ok():
                    raise

    def publish(self, frame):
        stamp = self.get_clock().now().to_msg()
        img = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        self.pub_img.publish(img)
        if self.info is not None:
            self.info.header.stamp, self.info.header.frame_id = stamp, self.frame_id
            self.pub_info.publish(self.info)
        if self.pub_jpg.get_subscription_count() > 0:
            ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                msg = CompressedImage(format='jpeg', data=jpg.tobytes())
                msg.header = img.header
                self.pub_jpg.publish(msg)

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        if self.cap is not None:
            self.cap.release()


def main(args=None):
    rclpy.init(args=args)
    node = C270Camera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
