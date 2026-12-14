"""One local mavlink-router endpoint per Solo. ROS-independent for UDP tests."""
import socket
import threading
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav


MODE_IDS = {name: code for code, name in mavutil.mode_mapping_acm.items()}


class MavlinkBackend:
    def __init__(self, bridge, port=14540):
        self.bridge = bridge
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.settimeout(0.1)
        self.rx = mav.MAVLink(None)
        self.rx.robust_parsing = True
        self.tx = mav.MAVLink(self, srcComponent=mav.MAV_COMP_ID_ONBOARD_COMPUTER)
        self.lock = threading.Lock()
        self.peer = None
        self.heartbeat = float('-inf')

    def close(self):
        self.sock.close()

    def write(self, data):
        # pymavlink calls this while the TX lock is held.
        return self.sock.sendto(data, self.peer)

    def ready(self):
        return time.monotonic() - self.heartbeat < 3.0

    def read_loop(self):
        while self.bridge.running:
            try:
                data, peer = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError as exc:
                if self.bridge.running:
                    self.bridge.get_logger().error(f'MAVLink receive failed: {exc}')
                return
            for msg in self.rx.parse_buffer(data) or ():
                self.receive(msg, peer)

    def receive(self, msg, peer):
        b = self.bridge
        kind = msg.get_type()
        if kind == 'BAD_DATA':
            b.n_bad += 1
            return
        system = msg.get_srcSystem()
        if not system or msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        if kind == 'HEARTBEAT':
            if msg.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA:
                return
            with self.lock:
                # Pin the first FC for this process. A restarted router can change UDP port.
                if self.peer and system != self.tx.srcSystem:
                    return
                reconnect = peer != self.peer or not self.ready()
                self.peer = peer
                self.tx.srcSystem = system
                self.heartbeat = time.monotonic()
            mode = mavutil.mode_mapping_acm.get(msg.custom_mode, 'UNKNOWN')
            b.update_state(mode, bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED))
            if reconnect:
                # Request position at 10 Hz even when no GCS is connected.
                try:
                    with self.lock:
                        self.tx.command_long_send(system, mav.MAV_COMP_ID_AUTOPILOT1,
                                                  mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                  mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                                                  100000, 0, 0, 0, 0, 0)
                except OSError as exc:
                    b.get_logger().warn(f'Cannot request position stream: {exc}')
        elif peer != self.peer or system != self.tx.srcSystem or not self.ready():
            return
        elif kind == 'GLOBAL_POSITION_INT':
            b.position(msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000, msg.relative_alt / 1000,
                       msg.vx / 100, msg.vy / 100, msg.vz / 100,
                       -1 if msg.hdg == 65535 else msg.hdg / 100)
        elif kind == 'COMMAND_ACK':
            if (msg.target_system in (0, system)
                    and msg.target_component in (0, self.tx.srcComponent)):
                b.acks[msg.command] = msg.result
        elif kind == 'SYS_STATUS' and msg.voltage_battery != 65535:
            b.battery(msg.voltage_battery / 1000)
        elif kind == 'GPS_RAW_INT' and msg.satellites_visible != 255:
            b.satellites(msg.satellites_visible)

    def send(self, command, value):
        with self.lock:
            if not self.ready():
                return False
            target = (self.tx.srcSystem, mav.MAV_COMP_ID_AUTOPILOT1)
            if command == 'velocity':
                self.tx.set_position_target_local_ned_send(
                    int(time.monotonic() * 1000) & 0xffffffff, *target,
                    mav.MAV_FRAME_LOCAL_NED, 0x0DC7, 0, 0, 0, *value, 0, 0, 0, 0, 0)
            elif command == 'mode':
                mode = MODE_IDS[value]
                self.tx.command_long_send(*target, mav.MAV_CMD_DO_SET_MODE, 0,
                                          mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, 0, 0, 0, 0, 0)
            elif command == 'arm':
                self.tx.command_long_send(*target, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                          int(value), 0, 0, 0, 0, 0, 0)
            elif command == 'takeoff':
                self.tx.command_long_send(*target, mav.MAV_CMD_NAV_TAKEOFF, 0,
                                          0, 0, 0, 0, 0, 0, value)
            else:
                raise ValueError(command)
            return True
