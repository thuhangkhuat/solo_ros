"""AprilTag on the ground robot -> /uav1/target/observation (world) for the MPC (target_mode: camera).

    /<vehicle>/camera/detections  apriltag_msgs/AprilTagDetectionArray (in, apriltag_ros)
    TF <vehicle>/base_link -> <vehicle>/tag36h11:<id>  (in: static mount + apriltag_ros PnP pose)
    /uav1/mpc/pose                PoseStamped, world (in, solo_link): position + heading
    /uav1/target/observation      PoseStamped, world (out, stamped with the image time)
    /mpc/target_status            std_msgs/String JSON (out, 2 Hz): seen, age, body/world position

The whole image counts: apriltag_ros runs on the full rectified frame, and any
detection of the configured id is used (the controller still steers to keep the
tag within viewing_radius). The tag position comes from the PnP pose, not from
the barometric altitude. Body -> world uses the vehicle pose at the image time,
yaw only: the C270 hangs in the gimbal, which keeps it pointing down when the
vehicle tilts.

The published point is where the vehicle must be for the camera to look
straight down at the tag (aim: camera): the tag position minus the horizontal
camera mount offset (base_link -> camera_optical, ~10 cm forward). The MPC then
centres the tag in the image instead of under the airframe, and its viewing box
is centred on the camera footprint. aim: tag publishes the tag itself.

Settings (YAML `target_observer:` section of the --settings file):
    tag_id: 0            tag on the robot
    vehicle: null        bridge namespace; null = $SOLO_NAME, else solo3
    aim: camera          camera | tag (see above)
"""

import json
import os
from pathlib import Path

import numpy as np
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from solo_mpc_hardware.core.sensors import PoseHistory
from solo_mpc_hardware.ros_utils import pose_arrays, pose_message, qos_profile_sensor_data, run_node, seconds

DEFAULTS = dict(tag_id=0, vehicle=None, aim="camera")
TF_WAIT = 0.3          # s: a detection waits this long for its tag TF (same image stamp)


class TargetObserver(Node):
    def __init__(self, args):
        super().__init__("target_observer")
        if len(args.names) != 1:
            raise ValueError("target_observer serves exactly one vehicle")
        self.args = args
        self.name = n = args.names[0]
        cfg = {**DEFAULTS, **args.settings_data.get("target_observer", {})}
        self.tag_id = int(cfg["tag_id"])
        v = (cfg["vehicle"] or os.environ.get("SOLO_NAME", "solo3")).strip("/")
        self.base = f"{v}/base_link"
        self.camera = f"{v}/camera_optical"
        if cfg["aim"] not in ("camera", "tag"):
            raise ValueError("target_observer.aim must be camera or tag")
        self.aim = cfg["aim"]
        self.mount = None         # base_link -> camera_optical translation (static TF)
        self.history = PoseHistory(args.settings_data["frame_history_tolerance"])
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)   # no blocking lookups: see resolve()
        self.pending = []         # (stamp msg, stamp s): detections waiting for their TF
        self.last = None          # dict of the last accepted observation
        self.n_frames = self.n_seen = 0
        self.problem = "no detections message yet"
        self.pub = self.create_publisher(PoseStamped, f"/{n}/target/observation", 10)
        self.status_pub = self.create_publisher(String, "/mpc/target_status", 10)
        self.create_subscription(PoseStamped, f"/{n}/mpc/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, f"/{v}/camera/detections", self.on_detections,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.resolve)
        self.create_timer(0.5, self.publish_status)
        run_dir = getattr(args, "run_dir", "")
        self.log = open(Path(run_dir, "target_observer.jsonl"), "a", buffering=1) if run_dir else None
        self.get_logger().info(f"target_observer: tag36h11 id {self.tag_id} from /{v}/camera/detections "
                               f"-> /{n}/target/observation")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        if msg.header.frame_id == "world":
            self.history.add(seconds(msg.header.stamp), *pose_arrays(msg))

    def on_detections(self, msg):
        stamp = seconds(msg.header.stamp)
        self.n_frames += 1
        if not any(d.id == self.tag_id for d in msg.detections):
            self.problem = "tag not in view"
            return
        self.pending.append((msg.header.stamp, stamp))
        self.resolve()

    def resolve(self):
        """Look up each pending detection's tag TF at its image time, without blocking."""
        child = f"{self.base.split('/')[0]}/tag36h11:{self.tag_id}"
        keep = []
        for stamp_msg, stamp in self.pending:
            try:
                t = self.tf.lookup_transform(self.base, child, Time.from_msg(stamp_msg))
            except Exception as exc:                  # not arrived yet, or never will
                if self.now() - stamp < TF_WAIT:
                    keep.append((stamp_msg, stamp))
                else:
                    self.problem = f"no TF {self.base} -> {child} at the image time: {type(exc).__name__}"
                continue
            self.observe(stamp_msg, stamp, t)
        self.pending = keep

    def camera_mount(self):
        if self.mount is None:
            try:
                m = self.tf.lookup_transform(self.base, self.camera, Time()).transform.translation
            except Exception:
                return None
            self.mount = np.array([m.x, m.y, 0.0])
        return self.mount

    def observe(self, stamp_msg, stamp, t):
        body = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
        mount = self.camera_mount()
        if mount is None:
            self.problem = f"no TF {self.base} -> {self.camera} (camera mount)"
            return
        aim = body - mount if self.aim == "camera" else body
        try:
            p, q = self.history.at(stamp)
        except ValueError:
            self.problem = "no vehicle pose at the image time (solo_link origin latched?)"
            return
        world = p + Rotation.from_quat(q).apply(aim)
        self.pub.publish(pose_message(world, stamp_msg))
        self.n_seen += 1
        self.problem = None
        # status fwd/right: tag relative to the camera axis (image centre)
        self.last = {"stamp": stamp, "body": (body - mount).round(3).tolist(), "world": world.round(3).tolist()}
        if self.log:
            self.log.write(json.dumps({"stamp": stamp, "body": self.last["body"], "world": self.last["world"],
                                       "vehicle": np.round(p, 3).tolist()}) + "\n")

    def publish_status(self):
        age = None if self.last is None else round(self.now() - self.last["stamp"], 2)
        status = {"tag_id": self.tag_id, "seen": self.problem is None and age is not None and age < 0.5,
                  "age": age, "problem": self.problem, "frames": self.n_frames, "observations": self.n_seen}
        if self.last is not None:
            b = self.last["body"]
            status.update(fwd=b[0], right=-b[1], height_below=-b[2], world=self.last["world"])
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        if self.log:
            self.log.close()
        super().destroy_node()


def main():
    run_node(TargetObserver, "AprilTag detections -> MPC target observation (world)")
