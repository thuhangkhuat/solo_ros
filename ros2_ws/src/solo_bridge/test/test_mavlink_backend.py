"""Loopback test with real MAVLink 2 packets and no ROS or UART dependency."""
import socket
import threading
import unittest
from unittest.mock import Mock

from solo_bridge.mavlink_backend import MavlinkBackend, mav


class BackendTest(unittest.TestCase):
    def setUp(self):
        self.bridge = Mock(acks={}, running=True, n_bad=0)
        self.backend = MavlinkBackend(self.bridge, port=0)
        self.addCleanup(self.backend.close)
        self.router = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.router.close)
        self.router.connect(self.backend.sock.getsockname())
        self.router.settimeout(1)
        self.fc = mav.MAVLink(None, srcSystem=2, srcComponent=1)
        self.reader = threading.Thread(target=self.backend.read_loop)
        self.reader.start()
        self.addCleanup(self.stop)

    def stop(self):
        self.bridge.running = False
        self.reader.join(1)
        self.assertFalse(self.reader.is_alive())

    def packet(self):
        return self.fc.decode(bytearray(self.router.recv(2048)))

    def heartbeat(self):
        self.router.send(self.fc.heartbeat_encode(2, 3, 129, 4, 4).pack(self.fc))

    def test_telemetry(self):
        done = threading.Event()
        self.bridge.position.side_effect = lambda *args: done.set()
        self.heartbeat()
        self.router.send(self.fc.sys_status_encode(0, 0, 0, 0, 15300, *([0] * 8)).pack(self.fc))
        self.router.send(self.fc.gps_raw_int_encode(0, 3, 0, 0, 0, 0, 0, 0, 0, 12).pack(self.fc))
        for target, result in [(191, 0), (190, 2)]:
            self.router.send(self.fc.command_ack_encode(400, result, 0, 0, 2, target).pack(self.fc))
        self.router.send(self.fc.global_position_int_encode(
            0, 110000000, -230000000, 25000, 1500, 50, -75, 100, 65535).pack(self.fc))
        self.assertTrue(done.wait(1))
        self.bridge.update_state.assert_called_once_with('GUIDED', True)
        self.bridge.position.assert_called_once_with(11, -23, 25, 1.5, .5, -.75, 1, -1)
        self.bridge.battery.assert_called_once_with(15.3)
        self.bridge.satellites.assert_called_once_with(12)
        self.assertEqual(self.bridge.acks, {400: 0})

    def test_commands(self):
        self.assertFalse(self.backend.send('arm', True))
        self.heartbeat()
        self.assertEqual(self.packet().command, mav.MAV_CMD_SET_MESSAGE_INTERVAL)
        for name, value, cmd, field, expected in [
                ('mode', 'LOITER', 176, 'param2', 5), ('arm', True, 400, 'param1', 1),
                ('arm', False, 400, 'param1', 0), ('takeoff', 3, 22, 'param7', 3)]:
            self.assertTrue(self.backend.send(name, value))
            msg = self.packet()
            self.assertEqual((msg.target_system, msg.target_component), (2, 1))
            self.assertEqual((msg.command, getattr(msg, field)), (cmd, expected))
        self.backend.send('velocity', (1, -2, .5))
        msg = self.packet()
        self.assertEqual((msg.coordinate_frame, msg.type_mask), (mav.MAV_FRAME_LOCAL_NED, 3527))
        self.assertEqual((msg.vx, msg.vy, msg.vz), (1, -2, .5))
