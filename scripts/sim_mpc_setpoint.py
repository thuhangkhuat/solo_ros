"""End-to-end MPC setpoint simulation inside the Pi container (isolated ROS domain).

Run on the Pi (the real /solo3 system keeps running; this uses domain 55, localhost only,
and the fake vehicle "simsolo"). Takes ~1 min; prints RESULT: OK / FAILED:
    scp scripts/sim_mpc_setpoint.py pi@10.42.0.1:solo_ros/runs/
    ssh pi@10.42.0.1 'docker exec solo bash -c "unset FASTRTPS_DEFAULT_PROFILES_FILE; \\
      export ROS_DOMAIN_ID=55 ROS_LOCALHOST_ONLY=1; source /ros2_ws/install/setup.bash; \\
      mkdir -p /ros2_ws/runs/sim && python3 -u /ros2_ws/runs/sim_mpc_setpoint.py /ros2_ws/runs/sim"'


fake Solo relay (pty) <-> solo_bridge <-> solo_link + controller + setpoint (setpoint.launch.py)
Scenario: on the ground (origin latches) -> GUIDED, ARM -> "RC" climb to SIM_ALT (default 1.5 m = flight_altitude) ->
goal fwd 5 m -> enable MPC -> goal right -3 m -> SPACE equivalent (disable).
"""
import json, math, os, pty, select, subprocess, sys, threading, time, tty

import rclpy
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from solo_mpc_hardware.fleet import fleet_names, select_uav
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from solo_interfaces.srv import SetMode

V = 'simsolo'
fleet = Path(get_package_share_directory('solo_mpc_hardware')) / 'config' / 'solo.yaml'
uav = select_uav(fleet_names(fleet), None)
OUT = sys.argv[1]
HDG = 30.0                               # nose 30 deg clockwise from north
SIM_ALT = float(os.environ.get('SIM_ALT', 1.5))  # RC climb height; must match flight_altitude
# Optional fake obstacle, a vertical pole: SIM_OBSTACLE="fwd,right,radius" in metres from the
# spot where the first goal is set (takeoff axes: fwd = nose), e.g. "2.5,0,0.4" = mid-way on the 5 m leg
OBST = None
if os.environ.get('SIM_OBSTACLE'):
    _f, _r, _rad = (float(x) for x in os.environ['SIM_OBSTACLE'].split(','))
    _h = math.radians(HDG)
    OBST = (_f * math.sin(_h) + _r * math.cos(_h),           # east
            _f * math.cos(_h) - _r * math.sin(_h), _rad)     # north, radius
LIDAR_YAW = -math.pi / 2                 # LD19 mount (ld19.launch.py / solo.yaml lidar_mount)
clearance = [math.inf]                   # closest approach to the obstacle surface
LAT0, LON0 = 10.7626220, 106.6601720
R = 6378137.0

# ------------------------------------------------------------- fake relay
class Solo:
    def __init__(self):
        self.n = self.e = 0.0; self.alt = 0.0
        self.v = [0.0, 0.0, 0.0]          # NED
        self.cmd = [0.0, 0.0, 0.0]; self.cmd_t = 0.0
        self.mode, self.armed = 'LOITER', 0
        self.n_v = 0

    def line(self, l, write):
        f = l.split(',')
        if f[0] == 'V':
            self.cmd = [float(x) for x in f[1:4]]; self.cmd_t = time.time(); self.n_v += 1
        elif f[0] == 'M':
            self.mode = f[1]; write('A,176,0')
        elif f[0] == 'ARM':
            self.armed = 1; write('A,400,0')
        elif f[0] == 'DISARM':
            self.armed = 0; write('A,400,0')

    def step(self, dt):
        if self.armed and self.alt < SIM_ALT - 0.05 and self.mode != 'GUIDED_HOLD':
            want = [0.0, 0.0, -0.6]       # RC climb (V lines ignored while climbing)
        elif self.armed and self.mode == 'GUIDED' and time.time() - self.cmd_t < 3.0:
            want = self.cmd
        else:
            want = [0.0, 0.0, 0.0]
        k = dt / 0.3
        self.v = [v + (w - v) * k for v, w in zip(self.v, want)]
        self.n += self.v[0] * dt; self.e += self.v[1] * dt
        self.alt = max(0.0, self.alt - self.v[2] * dt)

    def p_line(self):
        lat = LAT0 + math.degrees(self.n / R)
        lon = LON0 + math.degrees(self.e / (R * math.cos(math.radians(LAT0))))
        return 'P,%.7f,%.7f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%s,%d' % (
            lat, lon, 20 + self.alt, self.alt, *self.v, HDG, self.mode, self.armed)

solo = Solo()
m, s = pty.openpty(); tty.setraw(s); port = os.ttyname(s)

def relay():
    buf = b''; last = time.time(); last_p = 0
    write = lambda t: os.write(m, (t + '\n').encode())
    while True:
        now = time.time(); solo.step(now - last); last = now
        if now - last_p >= 0.2:               # P lines at 5 Hz like the real relay
            write(solo.p_line()); last_p = now
        if select.select([m], [], [], 0.02)[0]:
            buf += os.read(m, 4096)
            while b'\n' in buf:
                l, buf = buf.split(b'\n', 1); solo.line(l.decode().strip(), write)
threading.Thread(target=relay, daemon=True).start()

# ------------------------------------------------------------- processes
env = dict(os.environ, SOLO_NAME=V)
logs = open(f'{OUT}/sim_procs.log', 'w')
t_launch = time.time()
procs = [
    subprocess.Popen(['ros2', 'run', 'solo_bridge', 'bridge_node', '--ros-args', '-p', 'protocol:=text', '-p', f'port:={port}',
                      '-p', f'vehicle:={V}'], env=env, stdout=logs, stderr=subprocess.STDOUT),
    subprocess.Popen(['ros2', 'launch', 'solo_bridge', 'mpc_setpoint.launch.py', f'run_dir:={OUT}/run'],
                     env=env, stdout=logs, stderr=subprocess.STDOUT),
]

# ------------------------------------------------------------- driver node
rclpy.init()
node = Node('sim_driver')
scan_pub = node.create_publisher(LaserScan, f'/{V}/scan', 10)
off_pub = node.create_publisher(Vector3, '/mpc/setpoint_offset', 10)
state = {'pose': None, 'link': None, 'sp': None}
node.create_subscription(PoseStamped, f'/{uav}/mpc/pose', lambda msg: state.__setitem__('pose', msg), qos_profile_sensor_data)
node.create_subscription(String, '/mpc/link_status', lambda msg: state.__setitem__('link', json.loads(msg.data)), 10)
node.create_subscription(String, '/mpc/setpoint_status', lambda msg: state.__setitem__('sp', json.loads(msg.data)), 10)

def scan():
    msg = LaserScan(); msg.header.stamp = node.get_clock().now().to_msg(); msg.header.frame_id = f'{V}/base_laser'
    msg.angle_min, msg.angle_max = 0.0, 2 * math.pi; msg.angle_increment = 2 * math.pi / 450
    msg.range_min, msg.range_max = 0.02, 12.0; msg.ranges = [float('nan')] * 450
    if OBST is not None:
        ex, ny = solo.e - OBST[0], solo.n - OBST[1]           # drone - pole centre (ENU)
        clearance[0] = min(clearance[0], math.hypot(ex, ny) - OBST[2])
        yaw = math.radians(90.0 - HDG) + LIDAR_YAW            # laser x axis, ENU, CCW from east
        for i in range(450):
            th = yaw + i * msg.angle_increment
            dx, dy = math.cos(th), math.sin(th)
            b = dx * ex + dy * ny
            disc = b * b - (ex * ex + ny * ny - OBST[2] ** 2)
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0 < t < msg.range_max:
                    msg.ranges[i] = t
    scan_pub.publish(msg)
node.create_timer(0.1, scan)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

def call(client, req, timeout=10):
    client.wait_for_service(timeout_sec=timeout)
    f = client.call_async(req); t = time.time()
    while not f.done() and time.time() - t < timeout: time.sleep(0.05)
    return f.result()

def log(msg):
    print(f'{time.time() - t_launch:6.1f}s  {msg}', flush=True)

def world():
    p = state['pose']
    return None if p is None else (p.pose.position.x, p.pose.position.y, p.pose.position.z)

def wait(cond, timeout, what):
    t = time.time()
    while time.time() - t < timeout:
        if cond(): return True
        time.sleep(0.2)
    log(f'TIMEOUT waiting for {what}'); return False

def fly(seconds, label):
    t = time.time(); last = 0
    while time.time() - t < seconds:
        if time.time() - last >= 2:
            w, l, sp = world(), state['link'] or {}, state['sp'] or {}
            log(f'{label}: world=({w[0]:.2f},{w[1]:.2f},{w[2]:.2f}) NE=({solo.n:.2f},{solo.e:.2f}) '
                f'v=({solo.v[0]:+.2f},{solo.v[1]:+.2f}) link={l.get("reason")} dist={sp.get("distance")}')
            last = time.time()
        time.sleep(0.1)

ok = True
try:
    ok &= wait(lambda: world() is not None, 120, 'world origin + pose')
    log(f'origin latched, pose {world()}')
    log('set_mode GUIDED: %s' % call(node.create_client(SetMode, f'/{V}/set_mode'), SetMode.Request(mode='GUIDED')).success)
    log('arm: %s' % call(node.create_client(SetBool, f'/{V}/arm'), SetBool.Request(data=True)).success)
    ok &= wait(lambda: solo.alt >= SIM_ALT - 0.05, 30, f'climb to {SIM_ALT} m')
    log(f'at {solo.alt:.2f} m')
    enable = node.create_client(SetBool, '/mpc/enable')
    ok &= wait(lambda: (state['link'] or {}).get('reason') is not None, 180, 'solo_link status')
    off_pub.publish(Vector3(x=0.0, y=5.0, z=0.0)); time.sleep(1.0)
    log(f'setpoint: {state["sp"]}')
    start_ne = (solo.n, solo.e)
    for _ in range(60):                       # controller may still be compiling: retry enable
        r = call(enable, SetBool.Request(data=True))
        if r.success: break
        time.sleep(2)
    log(f'enable: {r.success} {r.message}')
    t_wait = time.time()
    ok &= wait(lambda: (state['link'] or {}).get('reason') == 'tracking', 240, 'MPC tracking')
    log(f'MPC tracking after {time.time() - t_wait:.1f} s from enable')
    fly(40 if OBST else 25, 'fwd 5')
    if OBST:
        log(f'obstacle: pole r={OBST[2]} m at E {OBST[0]:.2f} N {OBST[1]:.2f}; closest approach to its '
            f'surface {clearance[0]:.2f} m (ROBOT_RADIUS 0.40 + INFLATE_MARGIN 0.20)')
        ok &= clearance[0] > 0.4
    d = (solo.n - start_ne[0], solo.e - start_ne[1])
    log(f'moved N {d[0]:.2f} E {d[1]:.2f} m -> {math.hypot(*d):.2f} m at bearing '
        f'{math.degrees(math.atan2(d[1], d[0])):.1f} deg (expect ~5 m at {HDG} deg)')
    off_pub.publish(Vector3(x=-3.0, y=0.0, z=0.0)); time.sleep(0.5)
    start_ne = (solo.n, solo.e)
    fly(18, 'left 3')
    d = (solo.n - start_ne[0], solo.e - start_ne[1])
    log(f'moved N {d[0]:.2f} E {d[1]:.2f} m -> {math.hypot(*d):.2f} m at bearing '
        f'{math.degrees(math.atan2(d[1], d[0])):.1f} deg (expect ~3 m at {HDG - 90} deg)')
    n_before = solo.n_v
    log('disable: %s' % call(enable, SetBool.Request(data=False)).message)
    time.sleep(2)
    log(f'after disable: link={state["link"]["reason"]} V lines in 2 s={solo.n_v - n_before} (bridge hover)')
    max_speed = 0.0
finally:
    log('RESULT: ' + ('OK' if ok else 'FAILED'))
    for p in procs:
        p.send_signal(2)
    for p in procs:
        try: p.wait(15)
        except subprocess.TimeoutExpired: p.kill()
    # `ros2 run` does not always pass SIGINT on to the node it started
    subprocess.run(['pkill', '-INT', '-f', f'vehicle:={V}'])
