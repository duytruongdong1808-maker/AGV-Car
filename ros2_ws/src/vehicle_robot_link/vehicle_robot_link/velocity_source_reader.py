"""Read original DDS writer metadata using Jazzy's native rclcpp API."""

import ctypes
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist


class VelocitySourceReader:
    """Read in process; do not add a DDS relay that could replace the writer."""

    def __init__(self, domain_id):
        library = Path(get_package_prefix('vehicle_navigation')) / 'lib'
        self._native = ctypes.CDLL(str(library / 'libvehicle_velocity_source_reader.so'))
        self._native.vehicle_velocity_gid_size.argtypes = []
        self._native.vehicle_velocity_gid_size.restype = ctypes.c_size_t
        self._gid_size = int(self._native.vehicle_velocity_gid_size())
        if self._gid_size <= 0:
            raise RuntimeError('Native DDS reader reported an invalid GID size')
        self._native.vehicle_velocity_open.argtypes = [ctypes.c_size_t]
        self._native.vehicle_velocity_open.restype = ctypes.c_void_p
        self._native.vehicle_velocity_close.argtypes = [ctypes.c_void_p]
        self._native.vehicle_velocity_close.restype = None
        self._native.vehicle_velocity_take.argtypes = [
            ctypes.c_void_p, ctypes.c_uint, ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t,
        ]
        self._native.vehicle_velocity_take.restype = ctypes.c_int
        self._handle = self._native.vehicle_velocity_open(domain_id)
        if not self._handle:
            raise RuntimeError('Cannot start native DDS velocity reader')

    def take(self, lane):
        values = (ctypes.c_double * 6)()
        stamp = ctypes.c_int64()
        gid = (ctypes.c_uint8 * self._gid_size)()
        result = self._native.vehicle_velocity_take(
            self._handle, lane, values, ctypes.byref(stamp), gid, len(gid))
        if result < 0:
            raise RuntimeError('Native DDS velocity read failed')
        if not result:
            return None
        message = Twist()
        message.linear.x, message.linear.y, message.linear.z = values[:3]
        message.angular.x, message.angular.y, message.angular.z = values[3:]
        return message, {'source_timestamp': stamp.value, 'publisher_gid': bytes(gid)}

    def close(self):
        if self._handle:
            self._native.vehicle_velocity_close(self._handle)
            self._handle = None
