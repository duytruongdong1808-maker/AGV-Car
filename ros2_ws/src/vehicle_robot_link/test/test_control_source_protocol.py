# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vehicle_robot_link import drive_link
from vehicle_robot_link.session import DriveSession
from vehicle_robot_link.navigation_readiness import usable_drive_status


class ControlSourceProtocolTest(unittest.TestCase):
    def test_authenticated_source_packet_round_trips_with_v4(self):
        source_kind = getattr(drive_link.Kind, 'SET_SOURCE', None)
        self.assertIsNotNone(source_kind, 'authenticated source packet is missing')
        self.assertEqual(drive_link.VERSION, 4)
        secret = b'0123456789abcdef0123456789abcdef'
        packet = drive_link.encode(secret, source_kind, 0x1234, 7, bytes((1,)))

        decoded = drive_link.decode(secret, packet, session_id=0x1234)

        self.assertEqual(decoded.kind, source_kind)
        self.assertEqual(decoded.payload, bytes((1,)))

    def test_state_bits_report_source_and_ps4_presence(self):
        state = drive_link.State(1, 2, 3, 0xFC, 0, 4, 0, 0, 0, 0, 0, 0, 0, 0)

        self.assertTrue(getattr(state, 'ps4_selected', False))
        self.assertTrue(getattr(state, 'ps4_active', False))
        self.assertTrue(getattr(state, 'motion_enabled', False))
        self.assertTrue(getattr(state, 'ps4_receiver_ready', False))
        self.assertTrue(getattr(state, 'ps4_connected', False))

    def test_navigation_readiness_rejects_ps4_source(self):
        state = {
            'version': 3, 'linked': True, 'armed': True, 'motion_enabled': True,
            'auto_locked': True, 'lease_age_ms': 0, 'stop_reason': 'none',
            'rtt_ms_p95': None, 'loss': 0.0, 'state_age_s': 0.0, 'boot_id': 1,
            'control_source': 'ps4', 'ps4_receiver_ready': True,
            'ps4_connected': True, 'ps4_active': False,
        }

        self.assertFalse(usable_drive_status(state))
        self.assertTrue(usable_drive_status(dict(state, control_source='rviz')))

    def test_source_change_is_sent_only_when_firmware_reports_disarmed(self):
        secret = b'0123456789abcdef0123456789abcdef'
        session = DriveSession(secret, ('127.0.0.1', 1), clock=lambda: 1.0)

        class SocketCapture:
            packets = []

            def send(self, packet):
                self.packets.append(packet)

        socket = SocketCapture()
        session._socket = socket
        session._session_id = 0x1234
        session._deadline = 10.0
        session._state = drive_link.State(1, 2, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        request = getattr(session, 'set_control_source', None)
        self.assertTrue(callable(request), 'safe source request API is missing')
        self.assertFalse(request('ps4'))

        session._state = drive_link.State(1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

        self.assertTrue(request('ps4'))
        self.assertEqual(len(socket.packets), 1)
        decoded = drive_link.decode(secret, socket.packets[0], session_id=0x1234)
        self.assertEqual(decoded.kind, drive_link.Kind.SET_SOURCE)
        self.assertEqual(decoded.payload, bytes((drive_link.ControlSource.PS4,)))


if __name__ == '__main__':
    unittest.main()
