"""Exercise real TCP/ROS conversions using isolated topics, without a flight controller."""

import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import Float32MultiArray, Int16


CRC_EXTRAS = {0: 50, 11: 89, 33: 104, 48: 41, 76: 152, 84: 143, 101: 102, 147: 154}
EXECUTABLE = sys.argv.pop(1) if len(sys.argv) > 1 else None


def checksum(data):
    crc = 0xffff
    for value in data:
        tmp = value ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff
    return crc


def frame(message_id, payload):
    body = struct.pack('<BBBBB', len(payload), 0, 254, 190, message_id) + payload
    return b'\xfe' + body + struct.pack('<H', checksum(body + bytes([CRC_EXTRAS[message_id]])))


class ServerIntegrationTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.node = rclpy.create_node('fcu_server_test_' + str(os.getpid()))
        self.prefix = '/fcu_server_test_' + str(os.getpid())
        self.messages = {name: [] for name in ('command', 'mission', 'goal', 'origin')}
        self.subscriptions = []
        for name, message_type in (
                ('command', Int16), ('mission', Float32MultiArray),
                ('goal', PoseStamped), ('origin', NavSatFix)):
            self.subscriptions.append(self.node.create_subscription(
                message_type, self.prefix + '/' + name,
                lambda message, key=name: self.messages[key].append(message), 100))
        self.publishers = {
            name: self.node.create_publisher(message_type, self.prefix + '/' + name, 100)
            for name, message_type in (
                ('battery', BatteryState), ('odometry', Odometry),
                ('gnss', NavSatFix), ('command', Int16))
        }
        self.sock = None
        self.buffer = bytearray()
        self.packets = []
        self.last_heartbeat = 0.0
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        command = [EXECUTABLE] if EXECUTABLE else ['ros2', 'run', 'fcu_core', 'fcu_server_001']
        command += ['--ros-args', '-p', 'DRONE_PORT:=' + str(port)]
        for source, destination in (
                ('~/command', 'command'), ('~/mission_001', 'mission'),
                ('~/goal_001', 'goal'), ('~/odom_global_001', 'odometry'),
                ('/fcu_bridge_001/gnss_origin', 'origin'),
                ('/fcu_bridge_001/battery_state', 'battery'), ('/gnss_global_001', 'gnss')):
            command += ['-r', source + ':=' + self.prefix + '/' + destination]
        self.log = tempfile.TemporaryFile(mode='w+')
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT)
        self.addCleanup(self.cleanup)
        deadline = time.monotonic() + 8
        while self.sock is None and time.monotonic() < deadline:
            try:
                self.sock = socket.create_connection(('127.0.0.1', port), timeout=0.2)
            except OSError:
                self.assertIsNone(self.process.poll(), 'Server exited before TCP connect')
                time.sleep(0.02)
        self.assertIsNotNone(self.sock, 'Server did not listen')
        self.sock.setblocking(False)
        self.wait_for(lambda: all(pub.get_subscription_count() for pub in self.publishers.values()))
        self.wait_for(lambda: all(
            self.node.count_publishers(self.prefix + '/' + name)
            for name in self.messages))

    def cleanup(self):
        if self.sock:
            self.sock.close()
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        if self.process.returncode not in (0, -15):
            self.log.seek(0)
            print(self.log.read())
        self.log.close()
        self.node.destroy_node()
        rclpy.shutdown()

    def pump(self):
        if time.monotonic() - self.last_heartbeat > 0.5:
            self.sock.sendall(frame(0, struct.pack('<IBBBBB', 0, 6, 8, 0, 4, 3)))
            self.last_heartbeat = time.monotonic()
        rclpy.spin_once(self.node, timeout_sec=0.01)
        try:
            data = self.sock.recv(65536)
            self.assertTrue(data, 'Server unexpectedly disconnected')
            self.buffer.extend(data)
        except BlockingIOError:
            pass
        while len(self.buffer) >= 8:
            self.assertEqual(self.buffer[0], 0xfe, 'Expected legacy MAVLink v1')
            size = self.buffer[1] + 8
            if len(self.buffer) < size:
                break
            packet = bytes(self.buffer[:size])
            del self.buffer[:size]
            message_id = packet[5]
            self.assertEqual(
                checksum(packet[1:-2] + bytes([CRC_EXTRAS[message_id]])),
                struct.unpack('<H', packet[-2:])[0])
            self.packets.append((message_id, packet[6:-2]))

    def wait_for(self, predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump()
            if predicate():
                return
        self.fail('Timed out waiting for ROS/TCP result')

    def test_commands_goals_origin_and_telemetry(self):
        for mode, expected in ((220, 1), (92, 2)):
            self.sock.sendall(frame(11, struct.pack('<IBB', 0, 1, mode)))
            self.wait_for(lambda: any(msg.data == expected for msg in self.messages['command']))
        for command_id, param1, expected in (
                (22, 0, 3), (21, 0, 4), (32, 1, 1011), (32, 2, 1012),
                (32, 3, 1013), (32, 5, 1005)):
            self.sock.sendall(frame(76, struct.pack(
                '<7fHBBB', param1, 0, 0, 0, 0, 0, 0, command_id, 1, 1, 0)))
            self.wait_for(lambda: any(msg.data == expected for msg in self.messages['command']))

        target = (1, 2, 3, 4, 5, 6, 7, 8, 9, 0.25, -0.5)
        self.sock.sendall(frame(84, struct.pack('<I11fHBBB', 0, *target, 0, 1, 1, 0)))
        self.wait_for(lambda: bool(self.messages['mission']))
        self.assertEqual(list(self.messages['mission'][-1].data), [0.25, -0.5] + list(range(1, 10)))
        self.wait_for(lambda: any(msg.data == 102 for msg in self.messages['command']))
        self.sock.sendall(frame(84, struct.pack('<I11fHBBB', 0, *target, 0, 1, 1, 2)))
        self.wait_for(lambda: bool(self.messages['goal']))
        goal = self.messages['goal'][-1]
        self.assertEqual(goal.header.frame_id, 'map')
        self.assertEqual((goal.pose.position.x, goal.pose.position.y, goal.pose.position.z), (1, -2, 3))
        self.assertEqual(goal.pose.orientation.w, 1)

        origin_payload = struct.pack('<iiiB', 312345678, 1212345678, 12345, 1)
        self.sock.sendall(frame(48, origin_payload))
        self.wait_for(lambda: bool(self.messages['origin']))
        origin = self.messages['origin'][-1]
        self.assertAlmostEqual(origin.latitude, 31.2345678)
        self.assertAlmostEqual(origin.longitude, 121.2345678)
        self.assertAlmostEqual(origin.altitude, 123.45)
        self.publishers['command'].publish(Int16(data=2003))
        self.wait_for(lambda: any(mid == 48 for mid, _ in self.packets))
        self.assertIn((48, origin_payload), self.packets)

        battery = BatteryState(voltage=12.5, current=1.25)
        self.publishers['battery'].publish(battery)
        self.wait_for(lambda: any(mid == 147 for mid, _ in self.packets))
        battery_payload = next(data for mid, data in self.packets if mid == 147)
        self.assertEqual(struct.unpack_from('<H', battery_payload, 12)[0], 12500)
        self.assertEqual(struct.unpack_from('<h', battery_payload, 30)[0], 125)

        odometry = Odometry()
        odometry.pose.pose.position.x = 1.25
        odometry.pose.pose.position.y = 2.5
        odometry.pose.pose.position.z = 3.75
        odometry.pose.pose.orientation.w = math.cos(0.25)
        odometry.pose.pose.orientation.z = math.sin(0.25)
        self.publishers['odometry'].publish(odometry)
        self.wait_for(lambda: any(mid == 101 for mid, _ in self.packets))
        pose = struct.unpack('<Q6f', next(data for mid, data in self.packets if mid == 101))
        self.assertEqual(pose[1:4], (125, -250, 375))
        self.assertAlmostEqual(pose[6], -0.5, places=5)

        gnss = NavSatFix(latitude=31.25, longitude=121.5, altitude=12.5)
        gnss.status.service = 0x3010
        self.publishers['gnss'].publish(gnss)
        self.wait_for(lambda: any(mid == 33 for mid, _ in self.packets))
        position = struct.unpack('<IiiiihhhH', next(data for mid, data in self.packets if mid == 33))
        self.assertEqual(position[1:4], (312500000, 1215000000, 12500))
        self.assertEqual(position[-1], 0x3010)

        self.publishers['command'].publish(Int16(data=2002))
        self.wait_for(lambda: any(
            mid == 0 and data[6] & 128 for mid, data in self.packets), timeout=3)


if __name__ == '__main__':
    unittest.main()
