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

"""Verify the v2 drive-link wire format and decoder checks."""

import hmac
import pytest

from vehicle_robot_link.drive_link import COMMAND, Kind, decode, encode, read_secret


SECRET = b'0123456789abcdef0123456789abcdef'
HELLO_HEX = (
    '4f52434402010000000000000100000010000000000102030405060708090a0b0c0d0e0f'
    '4a4111b045087f6b32ed5b1f5ea176b52a77fd67ce4a1d6c1390e3b05bddb9ef'
)
COMMAND_HEX = (
    '4f52434402030000443322110700000010000000cdcccc3dcdcc4cbd9a99993e01000000'
    '9bc692ea1557379d7bcd8eca1394447ce1cae1baa03484c94c3371d14357e811'
)


def test_golden_hello():
    """Reproduce the bridge HELLO vector byte for byte."""
    nonce = bytes(range(16))
    assert encode(SECRET, Kind.HELLO, 0, 1, nonce).hex() == HELLO_HEX
    assert decode(SECRET, bytes.fromhex(HELLO_HEX)) == (Kind.HELLO, 0, 1, nonce)


def test_golden_command():
    """Reproduce the bridge CMD vector byte for byte."""
    payload = COMMAND.pack(0.1, -0.05, 0.3, 1)
    assert encode(SECRET, Kind.CMD, 0x11223344, 7, payload).hex() == COMMAND_HEX
    assert decode(SECRET, bytes.fromhex(COMMAND_HEX), session_id=0x11223344, after_seq=6) == (
        Kind.CMD, 0x11223344, 7, payload,
    )


def test_decoder_rejects_bad_tag_session_replay_and_size():
    """Reject unauthenticated, stale, and malformed datagrams."""
    command = bytes.fromhex(COMMAND_HEX)
    with pytest.raises(ValueError, match='tag'):
        decode(SECRET, command[:-1] + bytes([command[-1] ^ 1]))
    with pytest.raises(ValueError, match='session'):
        decode(SECRET, command, session_id=0x11223345)
    with pytest.raises(ValueError, match='sequence'):
        decode(SECRET, command, after_seq=7)
    for packet in (command[:19], command[:-1], command + b'\x00', bytes(257)):
        with pytest.raises(ValueError, match='length'):
            decode(SECRET, packet)


def test_decoder_rejects_authenticated_v1_packets():
    body = bytearray(bytes.fromhex(HELLO_HEX)[:-32])
    body[4] = 1
    packet = bytes(body) + hmac.digest(SECRET, body, 'sha256')
    with pytest.raises(ValueError, match='header'):
        decode(SECRET, packet)


def test_command_padding_is_zero_and_payload_is_sixteen_bytes():
    assert COMMAND.size == 16
    for auto in (0, 1):
        assert COMMAND.pack(0, 0, 0, auto) == bytes(12) + bytes([auto, 0, 0, 0])


def test_loads_only_the_first_line_of_a_valid_secret_file(tmp_path):
    """Reject missing, short or non-ASCII secrets without reading later lines."""
    path = tmp_path / 'secret'
    with pytest.raises(FileNotFoundError):
        read_secret(str(path))
    for invalid in (SECRET[:-1], SECRET[:-1] + b'\x80'):
        path.write_bytes(invalid)
        with pytest.raises(ValueError, match='32 ASCII'):
            read_secret(str(path))
    path.write_bytes(SECRET + b'\r\n\x80')
    assert read_secret(str(path)) == SECRET
