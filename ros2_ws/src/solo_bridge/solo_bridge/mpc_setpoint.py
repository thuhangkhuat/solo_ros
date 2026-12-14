"""Static goal for the MPC setpoint test (target_mode: ground_truth).

    /mpc/setpoint_offset  geometry_msgs/Vector3 (in)   x = right, y = forward (world axes:
                          the nose at takeoff), metres from the vehicle's current position.
                          (0, 0) = hold here. NaN in x = clear the goal (MPC then hovers).
    /target/ground_truth  geometry_msgs/PoseStamped (out, 10 Hz) the goal in world
    /mpc/setpoint_status  std_msgs/String (out, 2 Hz) JSON: goal, distance, reason

Runs next to the controller (mpc_setpoint.launch.py on the Pi): the controller drops
targets stamped more than target_timeout_sim from its clock, so the goal is
stamped here, not on the laptop that sends the offset. Without a goal nothing
is published and the controller holds "target_unavailable" (solo_link hovers).
"""

import json
import math

import numpy as np
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from std_msgs.msg import String

from solo_mpc_hardware.fleet import select_uav
from solo_mpc_hardware.ros_utils import pose_arrays, pose_message, qos_profile_sensor_data, run_node, seconds

MAX_OFFSET = 20.0          # m, longest accepted request
POSE_TIMEOUT = 1.0         # s, the request needs a fresh vehicle pose


class Setpoint(Node):
    def __init__(self, args):
        super().__init__("mpc_setpoint")
        if len(args.names) != 1:
            raise ValueError("the setpoint node drives exactly one vehicle")
        self.args = args
        self.name = n = select_uav(args.names, args.uav)
        x0, y0, x1, y1 = args.cfg["WORLD_BOUNDS"]
        m = args.cfg["GOAL_CLAMP_MARGIN"] + args.cfg["ROBOT_RADIUS"]
        self.bounds = (x0 + m, y0 + m, x1 - m, y1 - m)
        self.height = float(args.settings_data["target_height"])
        self.goal = None                         # world xy
        self.pose = None                         # (world xyz, ROS time of the pose)
        self.message = "no goal yet"
        self.goal_pub = self.create_publisher(PoseStamped, "/target/ground_truth", 10)
        self.status_pub = self.create_publisher(String, "/mpc/setpoint_status", 10)
        self.create_subscription(PoseStamped, f"/{n}/mpc/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Vector3, "/mpc/setpoint_offset", self.on_offset, 10)
        self.create_timer(0.1, self.publish_goal)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(f"setpoint for {n}: goals clamped to x {self.bounds[0]:.1f}..{self.bounds[2]:.1f}, "
                               f"y {self.bounds[1]:.1f}..{self.bounds[3]:.1f} (world)")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        if msg.header.frame_id == "world":
            self.pose = (pose_arrays(msg)[0], seconds(msg.header.stamp))

    def on_offset(self, msg):
        if math.isnan(msg.x):
            self.goal, self.message = None, "goal cleared"
            self.get_logger().info(self.message)
            return
        offset = np.array([msg.x, msg.y], float)
        if not np.isfinite(offset).all():
            self.message = "rejected: offset not finite"
        elif np.linalg.norm(offset) > MAX_OFFSET:
            self.message = f"rejected: offset {np.linalg.norm(offset):.1f} m > {MAX_OFFSET:.0f} m"
        elif self.pose is None or not 0 <= self.now() - self.pose[1] <= POSE_TIMEOUT:
            self.message = "rejected: no fresh world pose (is solo_link running, origin latched?)"
        else:
            want = self.pose[0][:2] + offset
            x0, y0, x1, y1 = self.bounds
            goal = np.array([np.clip(want[0], x0, x1), np.clip(want[1], y0, y1)])
            self.goal = goal
            clamped = " (clamped to the field)" if not np.allclose(goal, want) else ""
            self.message = (f"goal right {offset[0]:+.1f} fwd {offset[1]:+.1f} m -> world "
                            f"({goal[0]:.1f}, {goal[1]:.1f}){clamped}")
        self.get_logger().info(self.message)

    def publish_goal(self):
        if self.goal is not None:
            stamp = self.get_clock().now().to_msg()
            self.goal_pub.publish(pose_message([*self.goal, self.height], stamp))

    def publish_status(self):
        status = {"goal": None if self.goal is None else [round(float(v), 2) for v in self.goal],
                  "message": self.message}
        if self.goal is not None and self.pose is not None:
            error = self.goal - self.pose[0][:2]
            status["distance"] = round(float(np.linalg.norm(error)), 2)
            status["error_right_fwd"] = [round(float(v), 2) for v in error]
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    run_node(Setpoint, "Static MPC goal relative to the vehicle's position")
