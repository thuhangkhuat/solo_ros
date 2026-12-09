#!/usr/bin/env python3
"""Keyboard teleop for the Solo through solo_bridge (no MPC, LiDAR or camera).

Run in its own terminal (needs a TTY), with bridge.launch.py running:
    ros2 run solo_bridge teleop_key                          # vehicle = $SOLO_NAME, else solo3
    ros2 run solo_bridge teleop_key --ros-args -p vehicle:=solo1
On the laptop: bash scripts/teleop_laptop.sh (SOLO_NAME=solo1 bash ... for another Solo).

Velocity is "sticky": each key press adds one step and the command is held
until changed, then published at 10 Hz on /<vehicle>/cmd_vel. If this node dies the
bridge stops receiving cmd_vel and sends hover after cmd_timeout_s (0.5 s).

  w / s     forward / back         (BODY: relative to the nose; ENU: north / south)
  a / d     left / right           (ENU: west / east)
  r / f     up / down
  SPACE, x  stop: all velocities to 0 (hover)
  b         toggle frame BODY <-> ENU (only while stopped)

  Mode / arming (upper case so a stray key does nothing):
  G  GUIDED      A  ARM          T  takeoff to takeoff_alt (needs GUIDED + armed)
  H  LOITER      L  LAND         R  RTL
  D  DISARM (refused above 0.3 m rel_alt: it would drop the vehicle)

  q, Ctrl+C  quit (sends zero velocity first)

  Status line also shows the nearest LiDAR return (obs=, side relative to the
  nose) and visible AprilTag ids (tag=) when sensors.launch.py is running.
  An obstacle closer than obstacle_warn_m only prints a warning; it does not brake.
"""
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool
from solo_interfaces.srv import SetMode, Takeoff

from tf2_ros import Buffer, TransformListener

from .sensor_summary import LaserYaw, closest_obstacle, direction

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:
    AprilTagDetectionArray = None

MOVES = {  # key -> (forward, left, up) in steps
    'w': (1, 0, 0), 's': (-1, 0, 0),
    'a': (0, 1, 0), 'd': (0, -1, 0),
    'r': (0, 0, 1), 'f': (0, 0, -1),
}
MODE_KEYS = {'G': 'GUIDED', 'H': 'LOITER', 'L': 'LAND', 'R': 'RTL'}


class TeleopKey(Node):
    def __init__(self):
        super().__init__('solo_teleop_key')
        dp = self.declare_parameter
        v = dp('vehicle', os.environ.get('SOLO_NAME', 'solo3')).value.strip('/')
        self.vehicle = v
        self.step_xy = float(dp('step_xy', 0.25).value)        # m/s per key press
        self.step_z = float(dp('step_z', 0.2).value)
        self.max_xy = float(dp('max_xy', 1.0).value)           # bridge clamps again (max_speed_xy)
        self.max_z = float(dp('max_z', 0.5).value)
        self.takeoff_alt = float(dp('takeoff_alt', 2.0).value)
        self.rate = float(dp('rate_hz', 10.0).value)
        self.warn_distance = float(dp('obstacle_warn_m', 1.0).value)   # LiDAR warning only, no braking
        self.scan_min_range = float(dp('scan_min_range', 0.3).value)
        self.frame = 'BODY'

        self.fwd = self.left = self.up = 0.0
        self.mode, self.armed = None, False
        self.rel_alt = self.heading = None          # (value, monotonic time)
        self.link_ok = False
        self.obstacle = None                        # ((range, angle) or None, monotonic time)
        self.too_close = False
        self.tags = None                            # (list of ids, monotonic time)
        self.lock = threading.Lock()

        self.pub = self.create_publisher(Twist, f'/{v}/cmd_vel', 10)
        self.create_subscription(String, f'/{v}/mode', self.on_mode, 10)
        self.create_subscription(Bool, f'/{v}/armed', self.on_armed, 10)
        self.create_subscription(Bool, f'/{v}/link_ok', lambda m: setattr(self, 'link_ok', m.data), 10)
        self.create_subscription(Float64, f'/{v}/rel_alt',
                                 lambda m: setattr(self, 'rel_alt', (m.data, time.monotonic())), 10)
        self.create_subscription(Float64, f'/{v}/heading_deg',
                                 lambda m: setattr(self, 'heading', (m.data, time.monotonic())), 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.laser_yaw = LaserYaw(self.tf_buffer, f'{v}/base_link')
        self.create_subscription(LaserScan, f'/{v}/scan', self.on_scan, qos_profile_sensor_data)
        if AprilTagDetectionArray is not None:
            self.create_subscription(AprilTagDetectionArray, f'/{v}/camera/detections', self.on_tags,
                                     qos_profile_sensor_data)
        self.cli_mode = self.create_client(SetMode, f'/{v}/set_mode')
        self.cli_arm = self.create_client(SetBool, f'/{v}/arm')
        self.cli_takeoff = self.create_client(Takeoff, f'/{v}/takeoff')
        self.create_timer(1.0 / self.rate, self.publish_cmd)

    # ------------------------------------------------------------- state
    def on_mode(self, msg):
        if msg.data != self.mode and self.mode is not None:
            # Leaving (or re-entering) GUIDED must not resume an old command
            self.stop(f'mode {self.mode} -> {msg.data}')
        self.mode = msg.data

    def on_armed(self, msg):
        if msg.data != self.armed:
            self.stop('ARMED' if msg.data else 'DISARMED')
        self.armed = msg.data

    def on_scan(self, msg):
        near = closest_obstacle(msg, self.scan_min_range)
        yaw = self.laser_yaw.get(msg.header.frame_id)
        if near is not None and yaw is None:
            near = None                             # side unknown until the mount TF arrives
            self.obstacle = None
            return
        if near is not None:                        # angle relative to the nose
            near = (near[0], math.atan2(math.sin(near[1] + yaw), math.cos(near[1] + yaw)))
        self.obstacle = (near, time.monotonic())
        close = near is not None and near[0] < self.warn_distance
        if close and not self.too_close:
            say(f'!! OBSTACLE {near[0]:.2f} m {direction(near[1])} - press SPACE / move away')
        self.too_close = close

    def on_tags(self, msg):
        self.tags = ([d.id for d in msg.detections], time.monotonic())

    @staticmethod
    def fresh(item, timeout=1.0):
        return item is not None and time.monotonic() - item[1] <= timeout

    # ----------------------------------------------------------- command
    def stop(self, why=None):
        with self.lock:
            moving = any((self.fwd, self.left, self.up))
            self.fwd = self.left = self.up = 0.0
        if why and moving:
            say(f'STOP ({why})')

    def move(self, key):
        df, dl, du = MOVES[key]
        with self.lock:
            self.fwd = clamp(self.fwd + df * self.step_xy, self.max_xy)
            self.left = clamp(self.left + dl * self.step_xy, self.max_xy)
            self.up = clamp(self.up + du * self.step_z, self.max_z)

    def enu_velocity(self):
        """(east, north, up) or None when BODY frame has no fresh heading."""
        with self.lock:
            f, l, u = self.fwd, self.left, self.up
        if self.frame == 'ENU':
            return -l, f, u                         # forward = north, left = west
        if f == 0.0 and l == 0.0:
            return 0.0, 0.0, u
        if not self.fresh(self.heading):
            return None
        h = math.radians(self.heading[0])           # clockwise from north
        east = f * math.sin(h) - l * math.cos(h)
        north = f * math.cos(h) + l * math.sin(h)
        return east, north, u

    def publish_cmd(self):
        v = self.enu_velocity()
        msg = Twist()
        if v is None:
            self.stop('no heading for BODY frame - press b for ENU')
        else:
            msg.linear.x, msg.linear.y, msg.linear.z = v
        self.pub.publish(msg)

    def publish_zero(self, times=5):
        for _ in range(times):
            self.pub.publish(Twist())
            time.sleep(0.05)

    # ----------------------------------------------------------- services
    def call(self, client, request, label):
        if not client.service_is_ready():
            say(f'{label}: service {client.srv_name} not available - is the bridge running?')
            return
        say(f'{label} ...')
        future = client.call_async(request)
        future.add_done_callback(lambda f: say(
            f'{label}: ' + (f'{"OK" if f.result().success else "FAILED"} - {f.result().message}'
                            if f.exception() is None else f'error {f.exception()}')))

    def command(self, key):
        if key in MODE_KEYS:
            self.stop()
            self.call(self.cli_mode, SetMode.Request(mode=MODE_KEYS[key]), f'mode {MODE_KEYS[key]}')
        elif key == 'A':
            self.call(self.cli_arm, SetBool.Request(data=True), 'ARM')
        elif key == 'D':
            if self.armed and not (self.fresh(self.rel_alt) and self.rel_alt[0] < 0.3):
                say('DISARM refused: not on the ground (rel_alt >= 0.3 m or unknown). Use L to land.')
                return
            self.call(self.cli_arm, SetBool.Request(data=False), 'DISARM')
        elif key == 'T':
            self.stop()
            self.call(self.cli_takeoff, Takeoff.Request(altitude=self.takeoff_alt),
                      f'takeoff {self.takeoff_alt:.1f} m')

    def status(self):
        with self.lock:
            f, l, u = self.fwd, self.left, self.up
        alt = f'{self.rel_alt[0]:5.2f}' if self.fresh(self.rel_alt) else '  -  '
        hdg = f'{self.heading[0]:5.1f}' if self.fresh(self.heading) else '  -  '
        if not self.fresh(self.obstacle):
            obs = 'obs=NO-LIDAR'
        elif self.obstacle[0] is None:
            obs = 'obs=clear'
        else:
            obs = f'obs={self.obstacle[0][0]:.1f}m {direction(self.obstacle[0][1])}'
        tag = ('tag=-' if not self.fresh(self.tags) else
               'tag=' + (','.join(map(str, self.tags[0])) or 'none'))
        return (f'{self.vehicle} link={"OK " if self.link_ok else "LOST"} {self.mode or "?":9s} '
                f'{"ARMED" if self.armed else "disarmed"} alt={alt} hdg={hdg} | {obs} {tag} | '
                f'{self.frame} fwd={f:+.2f} left={l:+.2f} up={u:+.2f}')


def clamp(v, lim):
    return max(-lim, min(lim, v))


_print_lock = threading.Lock()


def say(text):
    with _print_lock:
        sys.stdout.write('\r\033[K' + text + '\n')
        sys.stdout.flush()


def main(args=None):
    if not sys.stdin.isatty():
        print('teleop_key needs an interactive terminal (docker exec -it ...)')
        return
    rclpy.init(args=args)
    node = TeleopKey()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    print(__doc__.split('\n\n', 2)[2])
    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        last_status = 0.0
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
                if key == 'q':
                    break
                if key in MOVES:
                    node.move(key)
                elif key in (' ', 'x'):
                    node.stop()
                elif key == 'b':
                    if any((node.fwd, node.left, node.up)):
                        say('stop (SPACE) before changing frame')
                    else:
                        node.frame = 'ENU' if node.frame == 'BODY' else 'BODY'
                        say(f'frame: {node.frame}')
                elif key in 'GHLRADT':
                    node.command(key)
                last_status = 0.0
            if time.monotonic() - last_status > 0.5:
                with _print_lock:
                    sys.stdout.write('\r\033[K' + node.status())
                    sys.stdout.flush()
                last_status = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.stop()
        node.publish_zero()
        print('\nteleop_key: stopped (bridge keeps hovering while GUIDED)')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
