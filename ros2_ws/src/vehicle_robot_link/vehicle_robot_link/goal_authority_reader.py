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

"""Read goal-lane payloads with their original DDS writer metadata."""

import ctypes
from pathlib import Path

from ament_index_python.packages import get_package_prefix

from geometry_msgs.msg import Twist

from vehicle_operator_interfaces.msg import (
    CollisionSample,
    GoalEpoch,
    GuardedVelocity,
)


_GOAL_ID_CAPACITY = 129
_SAMPLE_ID_CAPACITY = 129


class GoalAuthorityReader:
    """Read goal lanes without losing original writer identities."""

    def __init__(self, domain_id: int) -> None:
        """Open the native reader for the requested ROS domain."""
        library = Path(get_package_prefix('vehicle_navigation')) / 'lib'
        self._native = ctypes.CDLL(
            str(library / 'libvehicle_velocity_source_reader.so')
        )
        self._native.vehicle_velocity_gid_size.argtypes = []
        self._native.vehicle_velocity_gid_size.restype = ctypes.c_size_t
        self._gid_size = int(self._native.vehicle_velocity_gid_size())
        if self._gid_size <= 0:
            raise RuntimeError(
                'Native DDS reader reported an invalid GID size'
            )
        self._native.vehicle_velocity_open.argtypes = [ctypes.c_size_t]
        self._native.vehicle_velocity_open.restype = ctypes.c_void_p
        self._native.vehicle_velocity_close.argtypes = [ctypes.c_void_p]
        self._native.vehicle_velocity_close.restype = None
        self._native.vehicle_goal_authority_take.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int64),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_char),
            ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_char),
            ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_int64),
            ctypes.POINTER(ctypes.c_uint8),
        ]
        self._native.vehicle_goal_authority_take.restype = ctypes.c_int
        self._handle = self._native.vehicle_velocity_open(domain_id)
        if not self._handle:
            raise RuntimeError(
                'Cannot start native DDS goal authority reader'
            )

    def take(self, lane: int):
        """Return (GoalEpoch|GuardedVelocity, exact DDS metadata), or None."""
        if lane not in (2, 3):
            raise ValueError(
                'goal authority lane must be 2 (epoch) or 3 '
                '(verified velocity)'
            )
        values = (ctypes.c_double * 6)()
        timestamp = ctypes.c_int64()
        gid = (ctypes.c_uint8 * self._gid_size)()
        goal_id = ctypes.create_string_buffer(_GOAL_ID_CAPACITY)
        generation = ctypes.c_uint64()
        active = ctypes.c_uint8()
        sample_id = ctypes.create_string_buffer(_SAMPLE_ID_CAPACITY)
        sequence = ctypes.c_uint64()
        stop_epoch = ctypes.c_uint64()
        steady_ns = ctypes.c_int64()
        clear = ctypes.c_uint8()
        result = self._native.vehicle_goal_authority_take(
            self._handle,
            lane,
            values,
            ctypes.byref(timestamp),
            gid,
            len(gid),
            goal_id,
            len(goal_id),
            ctypes.byref(generation),
            ctypes.byref(active),
            sample_id,
            len(sample_id),
            ctypes.byref(sequence),
            ctypes.byref(stop_epoch),
            ctypes.byref(steady_ns),
            ctypes.byref(clear),
        )
        if result < 0:
            raise RuntimeError('Native DDS goal authority read failed')
        if result == 0:
            return None
        try:
            decoded_goal_id = goal_id.value.decode('utf-8')
        except UnicodeDecodeError as exc:
            raise RuntimeError(
                'Native DDS goal ID is not valid UTF-8'
            ) from exc
        metadata = {
            'source_timestamp': timestamp.value,
            'publisher_gid': bytes(gid),
        }
        if lane == 2:
            return GoalEpoch(
                goal_id=decoded_goal_id,
                generation=generation.value,
                active=bool(active.value),
            ), metadata

        try:
            decoded_sample_id = sample_id.value.decode('utf-8')
        except UnicodeDecodeError as exc:
            raise RuntimeError(
                'Native DDS collision sample ID is not valid UTF-8'
            ) from exc
        velocity = Twist()
        velocity.linear.x, velocity.linear.y, velocity.linear.z = values[:3]
        velocity.angular.x, velocity.angular.y, velocity.angular.z = values[3:]
        sample = CollisionSample(
            instance=decoded_sample_id,
            sequence=sequence.value,
            stop_epoch=stop_epoch.value,
            steady_ns=steady_ns.value,
            clear=bool(clear.value),
        )
        return GuardedVelocity(
            goal_id=decoded_goal_id,
            goal_generation=generation.value,
            sample=sample,
            velocity=velocity,
        ), metadata

    def close(self) -> None:
        """Release the native DDS reader handle."""
        if self._handle:
            self._native.vehicle_velocity_close(self._handle)
            self._handle = None
