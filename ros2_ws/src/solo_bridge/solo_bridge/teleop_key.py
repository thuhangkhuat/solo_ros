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

  MPC setpoint test (mpc_setpoint.launch.py running on the Pi: bash scripts/mpc_pi.sh start):
  p         set a goal: "right forward" metres from here, in world axes (nose at takeoff),
            e.g. "0 5" = 5 m forward; "0 0" = hold here; "c" = clear the goal
  m         hand control to the MPC (needs GUIDED, armed; setpoint test: 1.0-3.5 m, the altitude at m is held;
            tracking: any altitude above 0.5 m, the altitude at m is held; press m only once the
            status shows TAG fwd/right (h = camera-measured height over the tag, not the barometer))
            any move key, SPACE or x takes control back at once (MPC disabled)

  q, Ctrl+C  quit (sends zero velocity first; disables the MPC if it has control)

  Status line also shows the nearest LiDAR return (obs=, side relative to the
  nose) and visible AprilTag ids (tag=) when sensors.launch.py is running.
  An obstacle closer than obstacle_warn_m only prints a warning; it does not brake.
"""
import json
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

from geometry_msgs.msg import Twist, Vector3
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
        uav = dp('uav_name', '').value
        self.mpc_prefix = f'/{uav}/mpc' if uav else '/mpc'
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
        self.mpc = False                            # True: the MPC has control, this node is silent
        self.mpc_since = 0.0
        self.mpc_status = None                      # (solo_link status dict, monotonic time)
        self.sp_status = None                       # (setpoint status dict, monotonic time)
        self.tag_status = None                      # (target_observer status dict, monotonic time)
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
        self.cli_mpc = self.create_client(SetBool, f'{self.mpc_prefix}/enable')
        self.pub_offset = self.create_publisher(Vector3, f'{self.mpc_prefix}/setpoint_offset', 10)
        self.create_subscription(String, f'{self.mpc_prefix}/link_status', self.on_mpc_status, 10)
        self.create_subscription(String, f'{self.mpc_prefix}/setpoint_status',
                                 lambda m: setattr(self, 'sp_status', (json.loads(m.data), time.monotonic())), 10)
        self.create_subscription(String, f'{self.mpc_prefix}/target_status',
                                 lambda m: setattr(self, 'tag_status', (json.loads(m.data), time.monotonic())), 10)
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

    def on_mpc_status(self, msg):
        status = json.loads(msg.data)
        self.mpc_status = (status, time.monotonic())
        # solo_link disables itself on a mode/arming change (pilot pressed Fly, failsafe):
        # take control back, at zero velocity. Grace period: the status may predate our enable.
        if self.mpc and not status['enabled'] and time.monotonic() - self.mpc_since > 1.0:
            self.mpc = False
            self.stop()
            say(f'MPC released control ({status["reason"]}) - teleop has control, velocity 0')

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
        if self.mpc:
            return                                  # solo_link publishes cmd_vel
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

    # --------------------------------------------------------------- MPC
    def mpc_on(self):
        if self.mpc:
            say('MPC already has control (any move key / SPACE takes it back)')
            return
        if not self.cli_mpc.service_is_ready():
            say(f'MPC: {self.mpc_prefix}/enable not available - start it on the Pi: bash scripts/mpc_pi.sh start')
            return
        self.stop()
        say('MPC enable ...')

        def done(f):
            if f.exception() is not None:
                say(f'MPC enable: error {f.exception()}')
            elif f.result().success:
                self.mpc_since = time.monotonic()
                self.mpc = True
                say(f'MPC has control ({f.result().message}) - any move key / SPACE / x takes it back')
            else:
                say(f'MPC enable FAILED - {f.result().message}')
        self.cli_mpc.call_async(SetBool.Request(data=True)).add_done_callback(done)

    def mpc_off(self, why):
        """Take control back now; the teleop command (zero unless a key follows) resumes at once."""
        if not self.mpc:
            return
        self.mpc = False
        say(f'MPC disabled ({why}) - teleop has control')
        if self.cli_mpc.service_is_ready():
            self.cli_mpc.call_async(SetBool.Request(data=False))

    def set_goal(self, text):
        words = text.replace(',', ' ').split()
        if not words:
            say('goal unchanged')
            return
        if words[0].lower() == 'c':
            self.pub_offset.publish(Vector3(x=math.nan, y=0.0, z=0.0))
            say('goal cleared (MPC hovers)')
            return
        try:
            right, fwd = float(words[0]), float(words[1])
        except (ValueError, IndexError):
            say('goal: type two numbers "right forward" in metres, e.g. "0 5"')
            return
        self.pub_offset.publish(Vector3(x=right, y=fwd, z=0.0))
        say(f'goal request: right {right:+.1f} m, forward {fwd:+.1f} m (see sp= in the status line)')

    def mpc_text(self):
        if not self.fresh(self.mpc_status, 2.0):
            return ''
        s = self.mpc_status[0]
        text = f' | MPC {"ON " if self.mpc else "off"} {s["reason"]}'
        if self.fresh(self.sp_status, 2.0):
            sp = self.sp_status[0]
            text += (' sp=none' if sp['goal'] is None else
                     f' sp={sp.get("distance", float("nan")):.1f}m')
        if self.fresh(self.tag_status, 2.0):
            tg = self.tag_status[0]
            text += (f' TAG fwd={tg["fwd"]:+.2f} right={tg["right"]:+.2f} h={tg["height_below"]:.2f}'
                     f' ids={",".join(map(str, tg.get("tags", [])))}'
                     if tg['seen'] else
                     f' TAG - ({tg.get("problem") or "lost"})')
        return text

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
                f'{self.frame} fwd={f:+.2f} left={l:+.2f} up={u:+.2f}' + self.mpc_text())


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
                    node.mpc_off(f'key {key}')
                    node.move(key)
                elif key in (' ', 'x'):
                    node.mpc_off('SPACE')
                    node.stop()
                elif key == 'm':
                    node.mpc_on()
                elif key == 'p':
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)   # line input
                    with _print_lock:
                        sys.stdout.write('\r\033[K')
                    try:
                        text = input('goal "right forward" m (0 0 = here, c = clear, Enter = cancel): ')
                    except EOFError:
                        text = ''
                    tty.setcbreak(sys.stdin.fileno())
                    node.set_goal(text)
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
        node.mpc_off('teleop quit')
        node.stop()
        node.publish_zero()
        print('\nteleop_key: stopped (bridge keeps hovering while GUIDED)')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
