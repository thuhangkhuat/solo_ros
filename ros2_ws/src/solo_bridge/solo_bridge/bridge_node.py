#!/usr/bin/env python3
"""solo_bridge - ROS 2 <-> solo_relay.py (i.MX6), same text protocol as solo_client.py.

Protocol (every line ends with '\\n'):
  relay -> Pi : P,lat,lon,alt,rel_alt,vn,ve,vd,hdg,mode,armed   (hdg < 0 = unavailable)
                A,cmd_id,result                                 (COMMAND_ACK)
  Pi -> relay : V,vn,ve,vd    (m/s, NED)
                M,<MODE>      ARM    DISARM (ack 400)    T,<alt> (ack 22)

Topics and services live under /<vehicle> (parameter `vehicle`, from SOLO_NAME in .env;
default solo3), so several Solos can share one ROS network: /solo1/..., /solo3/...
Topic:
  pub  /<vehicle>/global_position  sensor_msgs/NavSatFix   (lat, lon, alt AMSL)
  pub  /<vehicle>/rel_alt          std_msgs/Float64
  pub  /<vehicle>/velocity         geometry_msgs/TwistStamped (ENU)
  pub  /<vehicle>/heading_deg      std_msgs/Float64          (only when hdg >= 0)
  pub  /<vehicle>/mode             std_msgs/String
  pub  /<vehicle>/armed            std_msgs/Bool
  pub  /<vehicle>/link_ok          std_msgs/Bool             (1 Hz)
  sub  /<vehicle>/cmd_vel          geometry_msgs/Twist       (ENU by default, angular ignored)
Service:
  /<vehicle>/set_mode  solo_interfaces/SetMode
  /<vehicle>/arm       std_srvs/SetBool        (true = ARM, false = DISARM)
  /<vehicle>/takeoff   solo_interfaces/Takeoff
"""
import math
import os
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
import serial

from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool
from solo_interfaces.srv import SetMode, Takeoff

ACK = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED',
       4: 'FAILED', 5: 'IN_PROGRESS', None: 'NO_ACK'}
CMD_SET_MODE = 176
CMD_ARM_DISARM = 400
CMD_TAKEOFF = 22
IN_PROGRESS = 5
# Modes solo_relay.py understands (MODES in the relay); others are dropped there with no ACK
RELAY_MODES = {'STABILIZE', 'ALT_HOLD', 'AUTO', 'GUIDED', 'LOITER', 'RTL', 'LAND', 'BRAKE'}


def clamp(v, lim):
    return max(-lim, min(lim, v))


class SoloBridge(Node):
    def __init__(self):
        super().__init__('solo_bridge')
        dp = self.declare_parameter
        self.vehicle = dp('vehicle', os.environ.get('SOLO_NAME', 'solo3')).value.strip('/')
        self.port = dp('port', '/dev/ttyAMA0').value
        self.baud = int(dp('baud', 921600).value)
        self.cmd_frame = dp('cmd_frame', 'ENU').value.upper()
        self.tx_rate = float(dp('tx_rate_hz', 10.0).value)
        self.cmd_timeout = float(dp('cmd_timeout_s', 0.5).value)
        self.link_timeout = float(dp('link_timeout_s', 1.0).value)
        self.max_xy = float(dp('max_speed_xy', 2.0).value)
        self.max_z = float(dp('max_speed_z', 1.0).value)
        self.max_takeoff = float(dp('max_takeoff_alt', 10.0).value)
        self.takeoff_timeout = float(dp('takeoff_timeout', 20.0).value)   # s, then cmd_vel resumes
        self.shutdown_mode = dp('shutdown_mode', 'LOITER').value.strip().upper()
        self.frame_id = dp('frame_id', '').value or self.vehicle

        # state received from the relay
        self.mode = None
        self.rel_alt = None             # last rel_alt from the P lines (m above home)
        # (target_alt, deadline) while a GUIDED takeoff climbs: any V line would switch
        # ArduCopter from takeoff to velocity control and, on the ground, cancel the takeoff
        self.takeoff = None
        self.armed = False
        self.pos_time = 0.0          # monotonic time of the latest P line
        self.acks = {}
        # velocity command
        self.cmd = (0.0, 0.0, 0.0)   # vn, ve, vd (NED)
        self.cmd_stamp = None
        self.stale = True
        # serial
        self.ser = None
        self.ser_lock = threading.Lock()
        self.running = True
        self.n_p = self.n_bad = self.n_tx = 0

        v = self.vehicle
        self.pub_fix = self.create_publisher(NavSatFix, f'/{v}/global_position', 10)
        self.pub_rel = self.create_publisher(Float64, f'/{v}/rel_alt', 10)
        self.pub_vel = self.create_publisher(TwistStamped, f'/{v}/velocity', 10)
        self.pub_hdg = self.create_publisher(Float64, f'/{v}/heading_deg', 10)
        self.pub_mode = self.create_publisher(String, f'/{v}/mode', 10)
        self.pub_armed = self.create_publisher(Bool, f'/{v}/armed', 10)
        self.pub_link = self.create_publisher(Bool, f'/{v}/link_ok', 10)
        self.create_subscription(Twist, f'/{v}/cmd_vel', self.on_cmd, 10)

        # services block up to 3 s waiting for ACKs -> own group so the velocity timer keeps running
        srv_group = MutuallyExclusiveCallbackGroup()
        self.create_service(SetMode, f'/{v}/set_mode', self.srv_set_mode, callback_group=srv_group)
        self.create_service(SetBool, f'/{v}/arm', self.srv_arm, callback_group=srv_group)
        self.create_service(Takeoff, f'/{v}/takeoff', self.srv_takeoff, callback_group=srv_group)

        threading.Thread(target=self.read_loop, daemon=True).start()
        self.create_timer(1.0 / self.tx_rate, self.on_tx_timer)
        self.create_timer(1.0, self.on_link_timer)
        self.create_timer(5.0, self.on_stats)
        self.get_logger().info(f'solo_bridge /{v}: {self.port} @ {self.baud}, cmd_frame={self.cmd_frame}')

    # ================================================================ serial
    def open_serial(self):
        try:
            s = serial.Serial(self.port, self.baud, timeout=0.1, write_timeout=0.2)
            s.reset_input_buffer()
            self.get_logger().info(f'Opened {self.port}')
            return s
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'Cannot open {self.port}: {e}', throttle_duration_sec=5.0)
            return None

    def close_serial(self):
        with self.ser_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None

    def send_line(self, line):
        with self.ser_lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((line + '\n').encode('ascii'))
                return True
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'Serial write error: {e}', throttle_duration_sec=2.0)
                return False

    def read_loop(self):
        buf = b''
        while self.running:
            if self.ser is None:
                s = self.open_serial()
                if s is None:
                    time.sleep(1.0)
                    continue
                with self.ser_lock:
                    self.ser = s
                buf = b''
            try:
                buf += self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if self.running:
                    self.get_logger().error(f'Serial error: {e} -> reopening')
                self.close_serial()
                time.sleep(1.0)
                continue
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                self.parse(line.decode('ascii', errors='ignore').strip())
            if len(buf) > 1024:
                buf = b''

    # ==================================================================== RX
    def parse(self, line):
        f = line.split(',')
        try:
            if f[0] == 'A' and len(f) == 3:
                self.acks[int(f[1])] = int(f[2])
                return
            if f[0] != 'P' or len(f) != 11:
                return
            lat, lon, alt, rel, vn, ve, vd, hdg = map(float, f[1:9])
            mode, armed = f[9], f[10] == '1'
        except ValueError:
            self.n_bad += 1
            return

        if mode != self.mode:
            self.get_logger().info(f'Mode: {self.mode} -> {mode}')
        if armed != self.armed:
            self.get_logger().info('ARMED' if armed else 'DISARMED')
        self.mode, self.armed, self.rel_alt = mode, armed, rel
        self.pos_time = time.monotonic()
        self.n_p += 1

        if not rclpy.ok():
            return
        try:
            stamp = self.get_clock().now().to_msg()
            fix = NavSatFix()
            fix.header.stamp = stamp
            fix.header.frame_id = self.frame_id
            fix.status.status = NavSatStatus.STATUS_FIX if lat != 0.0 else NavSatStatus.STATUS_NO_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS
            fix.latitude, fix.longitude, fix.altitude = lat, lon, alt
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self.pub_fix.publish(fix)

            self.pub_rel.publish(Float64(data=rel))

            v = TwistStamped()
            v.header.stamp = stamp
            v.header.frame_id = 'enu'
            v.twist.linear.x, v.twist.linear.y, v.twist.linear.z = ve, vn, -vd
            self.pub_vel.publish(v)

            if hdg >= 0:
                self.pub_hdg.publish(Float64(data=hdg))
            self.pub_mode.publish(String(data=mode))
            self.pub_armed.publish(Bool(data=armed))
        except Exception:
            pass   # context is shutting down

    def link_ok(self):
        return time.monotonic() - self.pos_time < self.link_timeout

    def on_link_timer(self):
        ok = self.link_ok()
        self.pub_link.publish(Bool(data=ok))
        if not ok:
            self.get_logger().warn('No P lines from the relay - is solo_relay.py running?',
                                   throttle_duration_sec=5.0)

    # ==================================================================== TX
    def on_cmd(self, msg: Twist):
        if self.cmd_frame == 'ENU':
            vn, ve, vd = msg.linear.y, msg.linear.x, -msg.linear.z
        else:
            vn, ve, vd = msg.linear.x, msg.linear.y, msg.linear.z
        if not all(math.isfinite(x) for x in (vn, ve, vd)):
            self.get_logger().warn('Ignoring cmd_vel with NaN/Inf')
            return
        h = math.hypot(vn, ve)
        if h > self.max_xy:
            k = self.max_xy / h
            vn, ve = vn * k, ve * k
        if msg.angular.z != 0.0:
            self.get_logger().warn('Relay has no yaw-rate support - angular.z ignored',
                                   throttle_duration_sec=10.0)
        self.cmd = (vn, ve, clamp(vd, self.max_z))
        self.cmd_stamp = time.monotonic()

    def on_tx_timer(self):
        if self.cmd_stamp is None:
            return                                  # no command received yet
        fresh = time.monotonic() - self.cmd_stamp <= self.cmd_timeout
        if self.mode != 'GUIDED' or not self.armed:
            self.takeoff = None                     # mode change / disarm ends a takeoff
            if fresh:
                self.get_logger().warn(
                    f'cmd_vel received but mode={self.mode} armed={self.armed} -> not sent',
                    throttle_duration_sec=3.0)
            return
        if self.takeoff is not None:
            target, deadline = self.takeoff
            reached = self.rel_alt is not None and self.rel_alt >= 0.9 * target
            if reached or time.monotonic() > deadline:
                self.get_logger().info(
                    f'takeoff {"reached" if reached else "timed out"} (rel_alt={self.rel_alt} m)'
                    ' -> cmd_vel enabled')
                self.takeoff = None
            else:
                if fresh and any(self.cmd):
                    self.get_logger().warn('taking off - cmd_vel ignored until the target altitude',
                                           throttle_duration_sec=2.0)
                return
        if fresh:
            self.stale = False
            vn, ve, vd = self.cmd
        else:
            if not self.stale:
                self.get_logger().warn('cmd_vel lost -> sending V,0,0,0 (hover)')
            self.stale = True
            vn = ve = vd = 0.0
        if self.send_line('V,%.3f,%.3f,%.3f' % (vn, ve, vd)):
            self.n_tx += 1

    # =============================================================== services
    @staticmethod
    def wait_for(cond, timeout):
        t = time.monotonic()
        while time.monotonic() - t < timeout:
            if cond():
                return True
            time.sleep(0.02)
        return False

    def command(self, line, cmd_id, timeout=3.0):
        """Send a command and wait for the final ACK (IN_PROGRESS skipped). Returns result, or None if no ACK."""
        self.acks.pop(cmd_id, None)
        if not self.send_line(line):
            return None
        self.wait_for(lambda: self.acks.get(cmd_id) not in (None, IN_PROGRESS), timeout)
        return self.acks.get(cmd_id)

    def srv_set_mode(self, req, res):
        name = req.mode.strip().upper()
        if name not in RELAY_MODES:
            res.success = False
            res.message = f'relay does not support mode "{name}" (only: {", ".join(sorted(RELAY_MODES))})'
            return res
        r = self.command('M,' + name, CMD_SET_MODE)
        if r not in (None, 0):                       # FC rejected -> report immediately
            res.success, res.message = False, f'ACK {ACK.get(r, r)}, current mode: {self.mode}'
        else:                                        # ACCEPTED or no ACK -> confirm via P lines
            res.success = self.wait_for(lambda: self.mode == name, 2.0)
            res.message = f'ACK {ACK.get(r, r)}, current mode: {self.mode}'
        self.get_logger().info(f'set_mode {name}: {res.success}')
        return res

    def srv_arm(self, req, res):
        r = self.command('ARM' if req.data else 'DISARM', CMD_ARM_DISARM)
        res.success, res.message = (r == 0), ACK.get(r, str(r))
        self.get_logger().info(f'{"ARM" if req.data else "DISARM"}: {res.message}')
        return res

    def srv_takeoff(self, req, res):
        alt = float(req.altitude)
        if not 0.5 <= alt <= self.max_takeoff:
            res.success, res.message = False, f'altitude must be within [0.5, {self.max_takeoff}]'
        elif self.mode != 'GUIDED' or not self.armed:
            res.success, res.message = False, f'needs GUIDED + armed (now {self.mode}, armed={self.armed})'
        else:
            # Hold V lines from now: one arriving right after the ACK would cancel the climb
            self.takeoff = (alt, time.monotonic() + self.takeoff_timeout)
            r = self.command('T,%.1f' % alt, CMD_TAKEOFF)
            res.success, res.message = (r == 0), ACK.get(r, str(r))
            if not res.success:
                self.takeoff = None
            # ArduCopter refuses a takeoff target at or below its current altitude
            res.message += f' (rel_alt={self.rel_alt} m)'
        self.get_logger().info(f'takeoff {alt:.1f} m: {res.message}')
        return res

    # ================================================================== misc
    def on_stats(self):
        self.get_logger().info(
            f'P={self.n_p} bad={self.n_bad} V_sent={self.n_tx} | {self.mode} armed={self.armed} '
            f'| link={"OK" if self.link_ok() else "LOST"}')
        self.n_p = self.n_bad = self.n_tx = 0

    def shutdown(self):
        """Like Ctrl+C in solo_client: if we are in control, hold, then switch to LOITER."""
        if self.armed and self.mode == 'GUIDED':
            for _ in range(5):
                self.send_line('V,0.000,0.000,0.000')
                time.sleep(0.1)
            if self.shutdown_mode in RELAY_MODES:
                self.send_line('M,' + self.shutdown_mode)
                ok = self.wait_for(lambda: self.mode == self.shutdown_mode, 2.0)
                print(f'[solo_bridge] shutdown -> {self.shutdown_mode}: {ok}', flush=True)
        self.running = False
        self.close_serial()


def main(args=None):
    rclpy.init(args=args)
    node = SoloBridge()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
