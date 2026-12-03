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

"""Encode and authenticate ORC drive link v4 datagrams."""

from enum import IntEnum
import hmac
from pathlib import Path
from struct import Struct
from typing import NamedTuple


PORT = 8771
MAX_DATAGRAM = 256
TAG_SIZE = 32
VERSION = 4
NONCE_SIZE = 16
DEFAULT_SECRET_FILE = '~/.config/orc_k2/drive_link_secret'
HEADER = Struct('<4sBBHIIHH')
WELCOME = Struct('<16sIffHH')
COMMAND = Struct('<fffB3x')
STATE = Struct('<IIIBBHffffffHH')
SOURCE = Struct('<B')
BUFFER = Struct('<BB')
MAX_BUFFER_CM = 20


class Kind(IntEnum):
    """Packet types used by the bridge and the robot."""

    HELLO = 1
    WELCOME = 2
    CMD = 3
    ARM = 4
    STOP = 5
    STATE = 6
    CHALLENGE = 7
    JOIN = 8
    SET_SOURCE = 9
    GET_BUFFER = 10
    SET_BUFFER = 11
    BUFFER_STATE = 12


class ControlSource(IntEnum):
    """Motion authority selected by the firmware."""

    RVIZ = 0
    PS4 = 1


PAYLOAD_SIZES = {
    Kind.HELLO: NONCE_SIZE,
    Kind.WELCOME: WELCOME.size,
    Kind.CMD: COMMAND.size,
    Kind.ARM: 0,
    Kind.STOP: 0,
    Kind.STATE: STATE.size,
    Kind.CHALLENGE: 2 * NONCE_SIZE,
    Kind.JOIN: 2 * NONCE_SIZE,
    Kind.SET_SOURCE: SOURCE.size,
    Kind.GET_BUFFER: 0,
    Kind.SET_BUFFER: BUFFER.size,
    Kind.BUFFER_STATE: BUFFER.size,
}


class Packet(NamedTuple):
    """A verified datagram with the payload in wire order."""

    kind: Kind
    session_id: int
    seq: int
    payload: bytes


class State(NamedTuple):
    """Fields carried by a robot STATE packet."""

    boot_id: int
    sample_us: int
    last_cmd_seq: int
    flags: int
    stop_reason: int
    lease_age_ms: int
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float
    rx_bad_tag: int
    rx_replay: int

    @property
    def armed(self) -> bool:
        """Return the robot's armed flag."""
        return bool(self.flags & 1)

    @property
    def odom_valid(self) -> bool:
        """Return the robot's odometry validity flag."""
        return bool(self.flags & 2)

    @property
    def auto_locked(self) -> bool:
        """Return whether the robot enforced the Auto lock this cycle."""
        return bool(self.flags & 16)

    @property
    def motion_enabled(self) -> bool:
        """Return whether the firmware currently permits remote motion."""
        return bool(self.flags & 8)

    @property
    def ps4_selected(self) -> bool:
        """Return the motion source confirmed by firmware."""
        return bool(self.flags & 32)

    @property
    def ps4_active(self) -> bool:
        """Return whether the connected PS4 currently has active input."""
        return bool(self.flags & 4)

    @property
    def ps4_receiver_ready(self) -> bool:
        """Return whether the firmware can read the PS4 receiver."""
        return bool(self.flags & 64)

    @property
    def ps4_connected(self) -> bool:
        """Return whether a fresh PS4 connection is present."""
        return bool(self.flags & 128)


def read_secret(path: str) -> bytes:
    """Load the first line of the secret file as at least 32 ASCII bytes."""
    with Path(path).expanduser().open('rb') as stream:
        secret = stream.readline().rstrip(b'\r\n')
    if len(secret) < 32 or not secret.isascii():
        raise ValueError('secret must contain at least 32 ASCII characters')
    return secret


def encode(secret: bytes, kind: Kind, session_id: int, seq: int, payload: bytes = b'') -> bytes:
    """Pack a packet and append its HMAC-SHA256 tag."""
    if len(payload) != PAYLOAD_SIZES[kind]:
        raise ValueError('invalid payload length')
    body = HEADER.pack(b'ORCD', VERSION, kind, 0, session_id, seq, len(payload), 0) + payload
    return body + hmac.digest(secret, body, 'sha256')


def decode(
    secret: bytes, datagram: bytes, *, session_id: int | None = None, after_seq: int = 0,
) -> Packet:
    """Check framing, authentication, and optional session and replay constraints."""
    if not HEADER.size + TAG_SIZE <= len(datagram) <= MAX_DATAGRAM:
        raise ValueError('invalid datagram length')
    magic, version, kind, reserved, session, seq, size, tail = HEADER.unpack_from(datagram)
    if magic != b'ORCD' or version != VERSION or reserved or tail or kind not in PAYLOAD_SIZES:
        raise ValueError('invalid header')
    if size != PAYLOAD_SIZES[kind] or len(datagram) != HEADER.size + size + TAG_SIZE:
        raise ValueError('invalid payload length')
    body, tag = datagram[:-TAG_SIZE], datagram[-TAG_SIZE:]
    if not hmac.compare_digest(hmac.digest(secret, body, 'sha256'), tag):
        raise ValueError('invalid tag')
    if session_id is not None and session != session_id:
        raise ValueError('wrong session')
    if seq <= after_seq:
        raise ValueError('replayed sequence')
    return Packet(Kind(kind), session, seq, body[HEADER.size:])
