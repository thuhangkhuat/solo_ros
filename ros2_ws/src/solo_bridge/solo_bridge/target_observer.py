"""AprilTag bundle on the ground robot -> /<uav>/target/observation (world) for the MPC (target_mode: camera).

    /<vehicle>/camera/detections  apriltag_msgs/AprilTagDetectionArray (in, apriltag_ros)
    TF <vehicle>/base_link -> <vehicle>/tag36h11:<id>  (in: static mount + apriltag_ros PnP pose)
    /<uav>/mpc/pose                PoseStamped, world (in, solo_link): position + heading
    /<uav>/target/observation      PoseStamped, world (out, stamped with the image time)
    [/<uav>]/mpc/target_status            std_msgs/String JSON (out, 2 Hz): seen, age, tags, body/world position

The target is the bundle centre (the centre of its reference tag, tag 0): a large
tag in the middle and small tags around it, all on one sheet. Each detected tag
gives the centre through its own pose and its printed offset; the estimates are
averaged (weighted by tag area), so a single small tag at the image edge still
places the robot. The whole image counts: apriltag_ros runs on the full
rectified frame. Positions come from the PnP pose, not from the barometric
altitude. Body -> world uses the vehicle pose at the image time, yaw only: the
C270 hangs in the gimbal, which keeps it pointing down when the vehicle tilts.

The published point is where the vehicle must be for the camera to look
straight down at the bundle centre (aim: camera): the centre minus the
horizontal camera mount offset (base_link -> camera_optical, ~10 cm forward).
The MPC then centres the bundle in the image instead of under the airframe.
aim: tag publishes the bundle centre itself.

Settings (YAML `target_observer:` section of the --settings file):
    bundle:              tags on the sheet: [id, x, y] in metres, the tag centre relative to the
      - [0, 0.0, 0.0]    bundle centre as printed (x right, y down, reading the tags upright);
                         sizes are apriltag_ros' (apriltag.yaml tag.sizes). Default: tag 0 alone.
    tag_frame: [left, down]  apriltag_ros tag frame x, y axes relative to the printed tag (right |
                         left | up | down); [left, down] measured on the Pi (2026-12-10, apriltag_ros
                         3.4.0). Wrong axes: status "spread" grows to ~0.1-0.3 m with 2+ tags.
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
from solo_mpc_hardware.fleet import mpc_prefix, select_uav
from solo_mpc_hardware.ros_utils import pose_arrays, pose_message, qos_profile_sensor_data, run_node, seconds

DEFAULTS = dict(bundle=[[0, 0.0, 0.0]], tag_frame=["left", "down"], vehicle=None, aim="camera")
AXES = {"right": (1.0, 0.0), "left": (-1.0, 0.0), "down": (0.0, 1.0), "up": (0.0, -1.0)}   # printed (x right, y down)
TF_WAIT = 0.3          # s: a detection waits this long for its tag TFs (same image stamp)


def bundle_offsets(bundle, tag_frame):
    """{id: vector from the tag centre to the bundle centre, in that tag's apriltag_ros frame}."""
    if (len(tag_frame) != 2 or any(a not in AXES for a in tag_frame)
            or abs(np.dot(AXES[tag_frame[0]], AXES[tag_frame[1]])) > 0):
        raise ValueError("target_observer.tag_frame must be two perpendicular axes of right/left/up/down")
    ax, ay = np.array(AXES[tag_frame[0]]), np.array(AXES[tag_frame[1]])
    out = {}
    for entry in bundle:
        i, p = int(entry[0]), np.array([float(entry[1]), float(entry[2])])
        if i in out:
            raise ValueError(f"target_observer.bundle: tag {i} listed twice")
        out[i] = -np.array([p @ ax, p @ ay, 0.0])
    return out


def bundle_centre(poses, offsets, weights=None):
    """Weighted mean of the per-tag centre estimates and their spread (max distance to the mean).

    poses: {id: (translation (3,), quaternion xyzw)} in one frame.
    """
    est = {i: np.asarray(t, float) + Rotation.from_quat(q).apply(offsets[i]) for i, (t, q) in poses.items()}
    ids = sorted(est)
    w = np.array([1.0 if weights is None else weights.get(i, 1.0) for i in ids])
    pts = np.array([est[i] for i in ids])
    centre = (w[:, None] * pts).sum(0) / w.sum()
    spread = float(np.linalg.norm(pts - centre, axis=1).max())
    return centre, spread, est


class TargetObserver(Node):
    def __init__(self, args):
        super().__init__("target_observer")
        self.args = args
        requested = self.declare_parameter("uav_name", args.uav or "").value
        if args.uav and requested != args.uav:
            raise ValueError("uav_name and --uav must match")
        self.name = n = select_uav(args.names, requested)
        cfg = {**DEFAULTS, **args.settings_data.get("target_observer", {})}
        if "tag_id" in cfg:
            raise ValueError("target_observer.tag_id is replaced by bundle: [[id, 0, 0]]")
        self.offsets = bundle_offsets(cfg["bundle"], list(cfg["tag_frame"]))
        v = (cfg["vehicle"] or os.environ.get("SOLO_NAME", "solo3")).strip("/")
        self.ns = v
        self.base = f"{v}/base_link"
        self.camera = f"{v}/camera_optical"
        if cfg["aim"] not in ("camera", "tag"):
            raise ValueError("target_observer.aim must be camera or tag")
        self.aim = cfg["aim"]
        self.mount = None         # base_link -> camera_optical translation (static TF)
        self.history = PoseHistory(args.settings_data["frame_history_tolerance"])
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)   # no blocking lookups: see resolve()
        self.pending = []         # (stamp msg, stamp s, ids, {id: area px}): detections waiting for TFs
        self.last = None          # dict of the last accepted observation
        self.n_frames = self.n_seen = 0
        self.problem = "no detections message yet"
        self.pub = self.create_publisher(PoseStamped, f"/{n}/target/observation", 10)
        self.status_pub = self.create_publisher(String, f"{mpc_prefix(args.names, n)}/target_status", 10)
        self.create_subscription(PoseStamped, f"/{n}/mpc/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, f"/{v}/camera/detections", self.on_detections,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.resolve)
        self.create_timer(0.5, self.publish_status)
        run_dir = getattr(args, "run_dir", "")
        self.log = open(Path(run_dir, "target_observer.jsonl"), "a", buffering=1) if run_dir else None
        self.get_logger().info(f"target_observer: tag36h11 bundle {sorted(self.offsets)} "
                               f"(tag frame x/y {cfg['tag_frame']}) from /{v}/camera/detections "
                               f"-> /{n}/target/observation")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        if msg.header.frame_id == "world":
            self.history.add(seconds(msg.header.stamp), *pose_arrays(msg))

    def on_detections(self, msg):
        stamp = seconds(msg.header.stamp)
        self.n_frames += 1
        dets = [d for d in msg.detections if d.id in self.offsets]
        if not dets:
            self.problem = "tag not in view"
            return
        area = {}
        for d in dets:
            c = np.array([[p.x, p.y] for p in d.corners])
            x, y = c[:, 0], c[:, 1]
            area[d.id] = 0.5 * abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1))) if len(c) == 4 else 1.0
        self.pending.append((msg.header.stamp, stamp, sorted(area), area))
        self.resolve()

    def resolve(self):
        """Look up each pending detection's tag TFs at its image time, without blocking."""
        keep = []
        for stamp_msg, stamp, ids, area in self.pending:
            poses, missing = {}, None
            for i in ids:
                child = f"{self.ns}/tag36h11:{i}"
                try:
                    t = self.tf.lookup_transform(self.base, child, Time.from_msg(stamp_msg)).transform
                except Exception as exc:              # not arrived yet, or never will
                    missing = f"no TF {self.base} -> {child} at the image time: {type(exc).__name__}"
                    continue
                poses[i] = ((t.translation.x, t.translation.y, t.translation.z),
                            (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            if missing and self.now() - stamp < TF_WAIT:
                keep.append((stamp_msg, stamp, ids, area))      # the rest of this image's TFs may follow
                continue
            if poses:
                self.observe(stamp_msg, stamp, poses, area)
            else:
                self.problem = missing
        self.pending = keep

    def camera_mount(self):
        if self.mount is None:
            try:
                m = self.tf.lookup_transform(self.base, self.camera, Time()).transform.translation
            except Exception:
                return None
            self.mount = np.array([m.x, m.y, 0.0])
        return self.mount

    def observe(self, stamp_msg, stamp, poses, area):
        mount = self.camera_mount()
        if mount is None:
            self.problem = f"no TF {self.base} -> {self.camera} (camera mount)"
            return
        body, spread, est = bundle_centre(poses, self.offsets, area)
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
        # status fwd/right: bundle centre relative to the camera axis (image centre)
        self.last = {"stamp": stamp, "body": (body - mount).round(3).tolist(), "world": world.round(3).tolist(),
                     "tags": sorted(poses), "spread": round(spread, 3)}
        if self.log:
            self.log.write(json.dumps({"stamp": stamp, "body": self.last["body"], "world": self.last["world"],
                                       "vehicle": np.round(p, 3).tolist(), "tags": self.last["tags"],
                                       "spread": self.last["spread"],
                                       "per_tag": {str(i): np.round(e, 3).tolist() for i, e in est.items()}}) + "\n")

    def publish_status(self):
        age = None if self.last is None else round(self.now() - self.last["stamp"], 2)
        status = {"bundle": sorted(self.offsets), "seen": self.problem is None and age is not None and age < 0.5,
                  "age": age, "problem": self.problem, "frames": self.n_frames, "observations": self.n_seen}
        if self.last is not None:
            b = self.last["body"]
            status.update(fwd=b[0], right=-b[1], height_below=-b[2], world=self.last["world"],
                          tags=self.last["tags"], spread=self.last["spread"])
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        if self.log:
            self.log.close()
        super().destroy_node()


def main():
    run_node(TargetObserver, "AprilTag bundle detections -> MPC target observation (world)")
