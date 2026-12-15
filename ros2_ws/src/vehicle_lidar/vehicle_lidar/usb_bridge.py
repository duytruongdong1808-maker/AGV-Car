#!/usr/bin/env python3
"""LDS02RR USB host, bounded localhost bridge, capture, and replay CLI."""

from __future__ import annotations

import argparse
import collections
import contextlib
import copy
import csv
import ctypes as C
import ctypes.util
import datetime as dt
import json
import math
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import threading
import time
from typing import Any

from .protocol import (
    JsonLineBuffer,
    MAX_JSON_LINE_BYTES,
    PROTOCOL_VERSION,
    ProtocolError,
    check_start_safety,
    decode_console_line,
    validate_hello,
    validate_scan,
    validate_status,
)


BAUD_RATE = 115200
USB_TIMEOUT = -7
USB_NO_DEVICE = -4
USB_BUSY = -6
USB_NOT_SUPPORTED = -12
MAX_USB_CLIENTS = 4
CLIENT_QUEUE_FRAMES = 2
CAPTURE_QUEUE_FRAMES = 8
CAPTURE_CLOSE_TIMEOUT_S = 2.0


class UsbError(RuntimeError):
    pass


class UsbDisconnected(UsbError):
    pass


class ResponseTimeout(UsbError):
    pass


def cdc_endpoints(config: bytes) -> tuple[int, int, int, int]:
    """Discover CDC-ACM interfaces and bulk endpoints from descriptors."""
    interfaces: dict[int, dict[str, Any]] = {}
    unions: dict[int, int] = {}
    active: int | None = None
    offset = 0
    while offset + 2 <= len(config):
        length, kind = config[offset], config[offset + 1]
        if length < 2 or offset + length > len(config):
            raise UsbError("Malformed USB configuration descriptor")
        item = config[offset:offset + length]
        if kind == 4 and length >= 9:
            active = item[2]
            interfaces.setdefault(active, {
                "class": item[5], "subclass": item[6], "endpoints": []
            })
        elif kind == 5 and length >= 7 and active is not None:
            if item[3] & 0x03 == 0x02:
                interfaces[active]["endpoints"].append((item[2], item[3]))
        elif kind == 0x24 and length >= 5 and item[2] == 0x06 and active is not None:
            # CDC Union descriptor: master interface then one or more data interfaces.
            unions[active] = item[4]
        offset += length

    comm_candidates = [
        number for number, info in interfaces.items()
        if info["class"] == 0x02 and info["subclass"] == 0x02
    ]
    for comm in comm_candidates:
        data = unions.get(comm)
        if data is None:
            data = next((number for number, info in interfaces.items()
                        if number > comm and info["class"] == 0x0A), None)
        if data not in interfaces or interfaces[data]["class"] != 0x0A:
            continue
        bulk_in = next((address for address, _ in interfaces[data]["endpoints"]
                        if address & 0x80), None)
        bulk_out = next((address for address, _ in interfaces[data]["endpoints"]
                         if not address & 0x80), None)
        if bulk_in is not None and bulk_out is not None:
            return comm, data, bulk_in, bulk_out
    raise UsbError("CDC-ACM communication/data interfaces or bulk endpoints not found")


class CdcPort:
    """USB CDC-ACM over the file descriptor granted by termux-usb."""

    def __init__(self, fd: int):
        os.fstat(fd)
        library = ctypes.util.find_library("usb-1.0") or "libusb-1.0.so"
        try:
            self.lib = C.CDLL(library)
        except OSError as error:
            raise UsbError("libusb missing; in Termux run: pkg install libusb") from error
        self.fd: int | None = fd
        self.ctx = C.c_void_p()
        self.handle = C.c_void_p()
        self.claimed: list[int] = []
        self.comm = -1
        self.control_lines_set = False
        self.pending = JsonLineBuffer()
        try:
            self._bind()
            if hasattr(self.lib, "libusb_init_context"):
                class InitOption(C.Structure):
                    _fields_ = [("option", C.c_int), ("value", C.c_void_p)]
                options = (InitOption * 1)(InitOption(2, None))
                self._check(self.lib.libusb_init_context(C.byref(self.ctx), options, 1))
            else:
                self._check(self.lib.libusb_init(C.byref(self.ctx)))
            self._check(self.lib.libusb_wrap_sys_device(self.ctx, fd, C.byref(self.handle)))
            device = self._descriptor(1, 18)
            if len(device) < 12:
                raise UsbError("Short USB device descriptor")
            self.vid = int.from_bytes(device[8:10], "little")
            self.pid = int.from_bytes(device[10:12], "little")
            header = self._descriptor(2, 9)
            if len(header) < 9:
                raise UsbError("Short USB configuration descriptor")
            total = int.from_bytes(header[2:4], "little")
            if not 9 <= total <= 4096:
                raise UsbError("Invalid USB configuration length")
            self.comm, self.data, self.bulk_in, self.bulk_out = cdc_endpoints(
                self._descriptor(2, total)
            )
            self._claim_interfaces()
            # ESP32-S3 USB Serial/JTAG exposes a CDC-ACM console; line coding
            # is advisory at the USB layer because the firmware UART is separate.
            self._control(0x21, 0x20, 0, self.comm,
                          BAUD_RATE.to_bytes(4, "little") + b"\0\0\x08")
            self._control(0x21, 0x22, 3, self.comm)
            self.control_lines_set = True
        except Exception:
            self.close()
            raise

    def _bind(self) -> None:
        lib = self.lib
        lib.libusb_init.argtypes = [C.POINTER(C.c_void_p)]
        lib.libusb_init.restype = C.c_int
        if hasattr(lib, "libusb_init_context"):
            lib.libusb_init_context.argtypes = [C.POINTER(C.c_void_p), C.c_void_p, C.c_int]
            lib.libusb_init_context.restype = C.c_int
        lib.libusb_exit.argtypes = [C.c_void_p]
        lib.libusb_wrap_sys_device.argtypes = [C.c_void_p, C.c_ssize_t, C.POINTER(C.c_void_p)]
        lib.libusb_wrap_sys_device.restype = C.c_int
        lib.libusb_close.argtypes = [C.c_void_p]
        lib.libusb_claim_interface.argtypes = [C.c_void_p, C.c_int]
        lib.libusb_claim_interface.restype = C.c_int
        lib.libusb_release_interface.argtypes = [C.c_void_p, C.c_int]
        lib.libusb_release_interface.restype = C.c_int
        if hasattr(lib, "libusb_set_auto_detach_kernel_driver"):
            lib.libusb_set_auto_detach_kernel_driver.argtypes = [C.c_void_p, C.c_int]
            lib.libusb_set_auto_detach_kernel_driver.restype = C.c_int
        lib.libusb_control_transfer.argtypes = [
            C.c_void_p, C.c_uint8, C.c_uint8, C.c_uint16, C.c_uint16,
            C.c_void_p, C.c_uint16, C.c_uint
        ]
        lib.libusb_control_transfer.restype = C.c_int
        lib.libusb_bulk_transfer.argtypes = [
            C.c_void_p, C.c_uint8, C.c_void_p, C.c_int, C.POINTER(C.c_int), C.c_uint
        ]
        lib.libusb_bulk_transfer.restype = C.c_int
        lib.libusb_error_name.argtypes = [C.c_int]
        lib.libusb_error_name.restype = C.c_char_p

    def _claim_interfaces(self) -> None:
        # Android may bind a CDC driver before Termux receives its USB fd.
        # libusb detaches only interfaces we claim and reattaches on release.
        detach = "unavailable"
        if hasattr(self.lib, "libusb_set_auto_detach_kernel_driver"):
            result = self.lib.libusb_set_auto_detach_kernel_driver(self.handle, 1)
            if result == USB_NOT_SUPPORTED:
                detach = "unsupported"
            else:
                self._check(result)
                detach = "enabled"
        for interface in (self.comm, self.data):
            if interface in self.claimed:
                continue
            result = self.lib.libusb_claim_interface(self.handle, interface)
            if result == USB_BUSY:
                raise UsbError(
                    f"CDC interface {interface}: LIBUSB_ERROR_BUSY (-6); "
                    f"auto-detach={detach}. Another application or driver still owns "
                    "the interface; close USB serial apps and retry."
                )
            self._check(result)
            self.claimed.append(interface)

    def _check(self, result: int) -> int:
        if result < 0:
            name = self.lib.libusb_error_name(result).decode("ascii", "replace")
            if result == USB_NO_DEVICE:
                raise UsbDisconnected(f"libusb: {name} ({result})")
            raise UsbError(f"libusb: {name} ({result})")
        return result

    def _control(self, request_type: int, request: int, value: int, index: int,
                 payload: bytes = b"", length: int = 0) -> bytes:
        size = length if request_type & 0x80 else len(payload)
        buffer = C.create_string_buffer(payload, size) if size else None
        result = self._check(self.lib.libusb_control_transfer(
            self.handle, request_type, request, value, index, buffer, size, 1000
        ))
        if result != size:
            raise UsbError(f"Short USB control transfer: {result}/{size}")
        return buffer.raw[:result] if buffer is not None else b""

    def _descriptor(self, kind: int, length: int) -> bytes:
        return self._control(0x80, 6, kind << 8, 0, length=length)

    def write_line(self, line: str) -> None:
        if not line or "\n" in line or "\r" in line or len(line) > 64:
            raise ValueError("Firmware command must be one ASCII line of at most 64 characters")
        payload = (line + "\n").encode("ascii")
        buffer = C.create_string_buffer(payload)
        sent = C.c_int()
        self._check(self.lib.libusb_bulk_transfer(
            self.handle, self.bulk_out, buffer, len(payload), C.byref(sent), 1000
        ))
        if sent.value != len(payload):
            raise UsbError(f"Short USB write: {sent.value}/{len(payload)}")

    def read_chunk(self, timeout_ms: int = 100) -> bytes:
        if not 0 <= timeout_ms <= 1000:
            raise ValueError("USB read timeout must be between 0 and 1000 ms")
        timeout_ms = max(1, timeout_ms)
        buffer = C.create_string_buffer(1024)
        received = C.c_int()
        result = self.lib.libusb_bulk_transfer(
            self.handle, self.bulk_in, buffer, len(buffer),
            C.byref(received), timeout_ms,
        )
        if result < 0 and result != USB_TIMEOUT:
            self._check(result)
        if received.value < 0 or received.value > len(buffer):
            raise UsbError("USB read returned an invalid byte count")
        # libusb may return LIBUSB_ERROR_TIMEOUT after transferring bytes.
        # The transferred count is still valid and those bytes belong to the
        # current bounded stream frame.
        return buffer.raw[:received.value]

    def write_chunk(self, data: bytes, timeout_ms: int = 100) -> int:
        if not isinstance(data, bytes):
            raise TypeError("USB write data must be bytes")
        if not 0 <= timeout_ms <= 1000:
            raise ValueError("USB write timeout must be between 0 and 1000 ms")
        if not data:
            return 0
        timeout_ms = max(1, timeout_ms)
        buffer = C.create_string_buffer(data, len(data))
        sent = C.c_int()
        result = self.lib.libusb_bulk_transfer(
            self.handle, self.bulk_out, buffer, len(data),
            C.byref(sent), timeout_ms,
        )
        if result < 0 and result != USB_TIMEOUT:
            self._check(result)
        if sent.value < 0 or sent.value > len(data):
            raise UsbError("USB write returned an invalid byte count")
        return sent.value

    def read_lines(self, timeout_ms: int = 100) -> list[bytes]:
        data = self.read_chunk(timeout_ms)
        return self.pending.feed(data) if data else []

    def close(self) -> None:
        if self.handle.value:
            if self.control_lines_set:
                try:
                    self._control(0x21, 0x22, 0, self.comm)
                except UsbError:
                    pass
                self.control_lines_set = False
            for interface in reversed(self.claimed):
                try:
                    self.lib.libusb_release_interface(self.handle, interface)
                except Exception:
                    pass
            self.claimed.clear()
            self.lib.libusb_close(self.handle)
            self.handle = C.c_void_p()
        if self.ctx.value:
            self.lib.libusb_exit(self.ctx)
            self.ctx = C.c_void_p()
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class SerialPort:
    """pyserial backend for Windows/Linux protocol tests on the same firmware."""

    def __init__(self, port: str):
        try:
            import serial
        except ImportError as error:
            raise UsbError("PC serial backend needs pyserial: python -m pip install pyserial") from error
        try:
            self.serial = serial.Serial(
                port=None, baudrate=BAUD_RATE, timeout=0.1, write_timeout=0.5,
                exclusive=True if os.name == "posix" else None,
            )
            self.serial.dtr = True
            self.serial.rts = False
            self.serial.port = port
            self.serial.open()
        except serial.SerialException as error:
            raise UsbError(f"Cannot open serial port {port}: {error}") from error
        self.pending = JsonLineBuffer()

    def write_line(self, line: str) -> None:
        if not line or "\n" in line or "\r" in line or len(line) > 64:
            raise ValueError("Firmware command must be one ASCII line of at most 64 characters")
        try:
            self.serial.write((line + "\n").encode("ascii"))
            self.serial.flush()
        except OSError as error:
            raise UsbDisconnected(f"Serial write failed: {error}") from error

    def read_lines(self, timeout_ms: int = 100) -> list[bytes]:
        data = self.read_chunk(timeout_ms)
        return self.pending.feed(data) if data else []

    def read_chunk(self, timeout_ms: int = 100) -> bytes:
        if not 0 <= timeout_ms <= 1000:
            raise ValueError("serial read timeout must be between 0 and 1000 ms")
        self.serial.timeout = max(0.001, timeout_ms / 1000.0)
        try:
            return self.serial.read(1024)
        except OSError as error:
            raise UsbDisconnected(f"Serial read failed: {error}") from error

    def write_chunk(self, data: bytes, timeout_ms: int = 100) -> int:
        if not isinstance(data, bytes):
            raise TypeError("serial write data must be bytes")
        if not 0 <= timeout_ms <= 1000:
            raise ValueError("serial write timeout must be between 0 and 1000 ms")
        self.serial.write_timeout = max(0.001, timeout_ms / 1000.0)
        try:
            return self.serial.write(data)
        except OSError as error:
            raise UsbDisconnected(f"Serial write failed: {error}") from error

    def close(self) -> None:
        if self.serial.is_open:
            self.serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class JsonLink:
    """NDJSON message link that skips legacy console diagnostics."""

    def __init__(self, port):
        self.port = port
        self.messages: collections.deque[dict[str, Any]] = collections.deque()
        self.malformed = 0

    def send(self, line: str) -> None:
        self.port.write_line(line)

    def read_message(self, timeout_s: float) -> dict[str, Any] | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.messages:
                return self.messages.popleft()
            remaining = max(1, int((deadline - time.monotonic()) * 1000))
            for line in self.port.read_lines(min(100, remaining)):
                try:
                    message = decode_console_line(line)
                except ProtocolError as error:
                    self.malformed += 1
                    print(f"Skipping invalid record: {error}", file=sys.stderr)
                    continue
                if message is not None:
                    self.messages.append(message)
            if self.messages:
                return self.messages.popleft()
        return None

    def wait_for(self, kind: str, timeout_s: float,
                 predicate=None) -> dict[str, Any]:
        deferred: list[dict[str, Any]] = []
        deadline = time.monotonic() + timeout_s
        try:
            while time.monotonic() < deadline:
                message = self.read_message(max(0.001, deadline - time.monotonic()))
                if message is None:
                    break
                if message.get("type") == kind and (predicate is None or predicate(message)):
                    return message
                deferred.append(message)
        finally:
            self.messages.extendleft(reversed(deferred))
        raise ResponseTimeout(f"No {kind} response from firmware within {timeout_s:g} s")

    def hello_and_status(self) -> tuple[dict[str, Any], dict[str, Any]]:
        self.send("hello")
        hello = validate_hello(self.wait_for("hello", 3.0))
        self.send("status")
        status = validate_status(self.wait_for("status", 3.0))
        return hello, status

    def wait_ack(self, command: str, timeout_s: float = 3.0) -> dict[str, Any]:
        return self.wait_for("ack", timeout_s,
                             lambda message: message.get("command") == command)


class Heartbeat:
    """Send the motor watchdog heartbeat independently of output/logging work."""

    def __init__(self, link: JsonLink, interval_s: float = 1.0):
        self.link = link
        self.interval_s = interval_s
        self.stop_event = threading.Event()
        self.failure: Exception | None = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        while not self.stop_event.wait(self.interval_s):
            try:
                self.link.send("ping")
            except Exception as error:
                self.failure = error
                self.stop_event.set()
                return

    def check(self) -> None:
        if self.failure is not None:
            raise UsbDisconnected(f"USB heartbeat failed: {self.failure}") from self.failure

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.5)


def is_termux() -> bool:
    return sys.executable.startswith("/data/data/com.termux/files/usr/")


def termux_devices() -> list[str]:
    try:
        result = subprocess.run(
            ["termux-usb", "-l"], text=True, capture_output=True, check=True
        )
    except FileNotFoundError as error:
        raise UsbError("termux-usb missing; install termux-api and the Termux:API app") from error
    except subprocess.CalledProcessError as error:
        raise UsbError(error.stderr.strip() or "termux-usb -l failed") from error
    try:
        paths = json.loads(result.stdout)
    except json.JSONDecodeError as error:
        raise UsbError(f"Unexpected termux-usb -l output: {result.stdout.strip()}") from error
    if not isinstance(paths, list) or not all(isinstance(path, str) for path in paths):
        raise UsbError("Unexpected termux-usb device list")
    return paths


def list_pc_ports() -> None:
    try:
        from serial.tools import list_ports
    except ImportError as error:
        raise UsbError("PC devices list needs pyserial: python -m pip install pyserial") from error
    for port in list_ports.comports():
        print(f"{port.device}\t{port.description}\t{port.hwid}")


def open_port(args):
    if args.port:
        return SerialPort(args.port)
    if is_termux():
        fd_text = os.environ.get("TERMUX_USB_FD")
        if fd_text is None:
            raise UsbError("Internal error: Termux USB callback did not pass TERMUX_USB_FD")
        return CdcPort(int(fd_text))
    raise UsbError("On PC, select the serial device explicitly with --port COMx")


def choose_termux_device(requested: str | None, wait_for_device: bool = False) -> str:
    while True:
        paths = termux_devices()
        if requested and requested in paths:
            return requested
        if len(paths) == 1:
            return paths[0]
        if not paths:
            if not wait_for_device:
                raise UsbError("No USB device found; connect the ESP32-S3 data cable")
        else:
            if requested:
                print(f"Waiting for selected USB device {requested}; multiple USB devices are present.",
                      file=sys.stderr)
            elif not wait_for_device:
                raise UsbError("Multiple USB devices found; choose one with --device PATH")
        time.sleep(2.0)


def invoke_termux_callback(device: str, args: list[str]) -> int:
    launcher = Path(__file__).with_name("usb_callback.sh").resolve()
    env = os.environ.copy()
    env["LIDAR_USB_PYTHON"] = sys.executable
    env["LIDAR_USB_ARGS"] = json.dumps(args)
    try:
        if not os.access(launcher, os.X_OK):
            os.chmod(launcher, 0o700)
        result = subprocess.run(
            ["termux-usb", "-r", "-E", "-e", str(launcher), device], env=env
        )
    except FileNotFoundError as error:
        raise UsbError("termux-usb missing; install termux-api and the Termux:API app") from error
    return result.returncode


def run_serve_full(args) -> int:
    from .usb_relay import (
        PrivateUnixListener,
        RelayDisconnected,
        UsbRelay,
    )

    if not is_termux():
        raise UsbError("serve-full must run in the native Termux Python environment")
    fd_text = os.environ.get("TERMUX_USB_FD")
    if fd_text is None:
        raise UsbError("serve-full needs the USB file descriptor granted by termux-usb")
    try:
        fd = int(fd_text)
    except ValueError as error:
        raise UsbError("TERMUX_USB_FD is not a valid descriptor") from error
    if fd < 0:
        raise UsbError("TERMUX_USB_FD is negative")

    listener = None
    client = None
    port = None
    relay = None
    try:
        temp_dir = os.environ.get("TMPDIR", "/tmp")
        listener = PrivateUnixListener(temp_dir, args.socket_name)
        print(
            f"Waiting for one ROS USB client on {listener.path}; "
            "no motor command or USB heartbeat is generated here.",
            file=sys.stderr,
            flush=True,
        )
        while client is None:
            client = listener.accept_one()
            if client is None:
                time.sleep(0.025)

        # Keep the inherited Termux descriptor unopened until the local ROS
        # owner is present. Firmware CAPS/session traffic starts only then.
        port = CdcPort(fd)
        fd = -1
        relay = UsbRelay(
            client,
            port,
            listener=listener,
            observer_timeout_s=args.observer_timeout,
        )
        client = None  # UsbRelay now owns it.
        port = None  # UsbRelay now owns the CDC descriptor.
        print(
            "Full USB relay active: one CDC descriptor, one local client; "
            "reconnect requires a new operator action.",
            file=sys.stderr,
            flush=True,
        )
        relay.run()
        return 0
    except RelayDisconnected as error:
        drops = relay.dropped_device_frames if relay is not None else 0
        print(f"Full USB relay closed: {error}; dropped sensor records={drops}; "
              "firmware lease/watchdog stops locally.",
              file=sys.stderr, flush=True)
        return 1
    finally:
        if relay is not None:
            relay.close()
        if client is not None:
            try:
                client.close()
            except OSError:
                pass
        if port is not None:
            port.close()
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass
        if listener is not None:
            listener.close()


def request_termux_fd(args, original_argv: list[str]) -> int:
    if not is_termux():
        raise UsbError("Android USB permission can only be requested in the main Termux shell")
    if os.environ.get("TERMUX_USB_FD") is not None:
        return main(original_argv, callback=True)
    device = choose_termux_device(args.device)
    result = invoke_termux_callback(device, original_argv)
    if args.command != "serve" or result != 75:
        return result

    # On detach, stop publishing/streaming and wait for permission on reattach.
    # A reconnect never inherits --start, so the firmware remains STOP.
    resumed_args = list(original_argv)
    resumed_args = [value for value in resumed_args if value != "--start"]
    requested = args.device
    while True:
        print("USB disconnected; the watchdog stops the motor. Waiting to reconnect (no automatic start).",
              file=sys.stderr, flush=True)
        device = choose_termux_device(requested, wait_for_device=True)
        if "--device" in resumed_args:
            index = resumed_args.index("--device")
            if index + 1 < len(resumed_args):
                resumed_args[index + 1] = device
        else:
            resumed_args = ["--device", device, *resumed_args]
        result = invoke_termux_callback(device, resumed_args)
        if result != 75:
            return result
        requested = device


class CaptureWriter:
    CSV_HEADER = [
        "capture_source", "received_utc", "boot_id", "seq",
        "angle_deg", "distance_mm", "valid", "quality",
        "scan_time_us", "coverage",
    ]

    def __init__(
        self,
        jsonl_path: str | None,
        csv_path: str | None,
        *,
        queue_frames: int = CAPTURE_QUEUE_FRAMES,
        close_timeout_s: float = CAPTURE_CLOSE_TIMEOUT_S,
    ):
        if type(queue_frames) is not int or queue_frames < 1:
            raise ValueError("queue_frames must be positive")
        if (isinstance(close_timeout_s, bool) or
                not isinstance(close_timeout_s, (int, float)) or
                not math.isfinite(close_timeout_s) or close_timeout_s < 0):
            raise ValueError("close_timeout_s must be non-negative")
        self.jsonl_path = Path(jsonl_path).expanduser() if jsonl_path else None
        self.csv_path = Path(csv_path).expanduser() if csv_path else None
        self.queue_frames = queue_frames
        self.close_timeout_s = close_timeout_s
        self._condition = threading.Condition()
        self._queue: collections.deque[tuple[dict[str, Any], str, str, int]] = collections.deque()
        self._dropped_scans = 0
        self._errors: list[str] = []
        self._active_write = False
        self._close_requested = False
        self._close_deadline: float | None = None
        self._timed_out = False
        self._jsonl = None
        self._csv_file = None
        self._csv_writer = None
        self._thread: threading.Thread | None = None
        if self.enabled:
            self._thread = threading.Thread(
                target=self._run, name="lidar-capture-writer", daemon=True
            )
            self._thread.start()

    @property
    def enabled(self) -> bool:
        return self.jsonl_path is not None or self.csv_path is not None

    @property
    def diagnostics(self) -> dict[str, Any]:
        with self._condition:
            return {
                "enabled": self.enabled,
                "dropped_scans": self._dropped_scans,
                "error": "; ".join(self._errors) or None,
                "pending": len(self._queue) + int(self._active_write),
                "timed_out": self._timed_out,
            }

    def _record_error(self, message: str) -> None:
        clean = message[:300]
        with self._condition:
            if clean not in self._errors and len(self._errors) < 4:
                self._errors.append(clean)
            self._condition.notify_all()

    def write_scan(self, scan: dict[str, Any], source: str) -> None:
        if not self.enabled:
            return
        with self._condition:
            if self._close_requested:
                self._dropped_scans += 1
                return
            try:
                frame = copy.deepcopy(scan)
                capture_source = str(source)
                received_utc = dt.datetime.now(dt.timezone.utc).isoformat(
                    timespec="milliseconds"
                )
                received_monotonic_ns = time.monotonic_ns()
            except Exception as error:
                message = f"Could not snapshot or timestamp scan for capture: {error}"[:300]
                if message not in self._errors and len(self._errors) < 4:
                    self._errors.append(message)
                self._condition.notify_all()
                return
            if len(self._queue) >= self.queue_frames:
                self._queue.popleft()
                self._dropped_scans += 1
            self._queue.append((frame, capture_source, received_utc, received_monotonic_ns))
            self._condition.notify()

    def _open_sinks(self) -> None:
        if self.jsonl_path is not None:
            try:
                self.jsonl_path.parent.mkdir(parents=True, exist_ok=True)
                self._jsonl = self.jsonl_path.open("a", encoding="utf-8", buffering=1)
            except Exception as error:
                self._record_error(f"Cannot open JSONL capture {self.jsonl_path}: {error}")
        if self.csv_path is not None:
            try:
                self.csv_path.parent.mkdir(parents=True, exist_ok=True)
                needs_header = not self.csv_path.exists() or self.csv_path.stat().st_size == 0
                self._csv_file = self.csv_path.open("a", encoding="utf-8", newline="")
                self._csv_writer = csv.writer(self._csv_file)
                if needs_header:
                    self._csv_writer.writerow(self.CSV_HEADER)
            except Exception as error:
                self._record_error(f"Cannot open CSV capture {self.csv_path}: {error}")

    def _write_frame(self, item: tuple[dict[str, Any], str, str, int]) -> None:
        scan, source, received, received_monotonic_ns = item
        if self._jsonl is not None:
            try:
                record = {
                    "capture_source": source,
                    "received_utc": received,
                    "received_monotonic_ns": received_monotonic_ns,
                    "frame": scan,
                }
                line = json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n"
                self._jsonl.write(line)
                self._jsonl.flush()
            except Exception as error:
                self._record_error(f"JSONL capture write failed: {error}")
        if self._csv_writer is not None:
            try:
                for angle, (distance, quality) in enumerate(
                    zip(scan["ranges_mm"], scan["quality"])
                ):
                    self._csv_writer.writerow([
                        source, received, scan["boot_id"], scan["seq"], angle,
                        distance, bool(distance), quality, scan["scan_time_us"],
                        scan["coverage"],
                    ])
                self._csv_file.flush()
            except Exception as error:
                self._record_error(f"CSV capture write failed: {error}")

    def _close_sinks(self) -> None:
        for name, stream in (("JSONL", self._jsonl), ("CSV", self._csv_file)):
            if stream is None:
                continue
            try:
                stream.close()
            except Exception as error:
                self._record_error(f"{name} capture close failed: {error}")

    def _run(self) -> None:
        try:
            self._open_sinks()
            while True:
                with self._condition:
                    while not self._queue and not self._close_requested:
                        self._condition.wait()
                    if not self._queue and self._close_requested:
                        break
                    item = self._queue.popleft()
                    self._active_write = True
                try:
                    self._write_frame(item)
                except Exception as error:
                    self._record_error(f"Capture worker failed to write scan: {error}")
                finally:
                    with self._condition:
                        self._active_write = False
                        self._condition.notify_all()
        except Exception as error:
            self._record_error(f"Capture worker failed: {error}")
        finally:
            self._close_sinks()

    def close(self) -> None:
        thread = self._thread
        if thread is None:
            return
        with self._condition:
            if not self._close_requested:
                self._close_requested = True
                self._close_deadline = time.monotonic() + self.close_timeout_s
                self._condition.notify_all()
            deadline = self._close_deadline
        if thread is threading.current_thread():
            return
        remaining = max(
            0.0,
            (deadline if deadline is not None else time.monotonic()) - time.monotonic(),
        )
        thread.join(timeout=remaining)
        if thread.is_alive():
            with self._condition:
                self._timed_out = True
                if "Capture close timed out; capture may be incomplete" not in self._errors:
                    if len(self._errors) >= 4:
                        self._errors[-1] = "Capture close timed out; capture may be incomplete"
                    else:
                        self._errors.append("Capture close timed out; capture may be incomplete")
                self._condition.notify_all()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class ClientQueue:
    """A bounded, isolated sender for one local TCP client."""

    def __init__(self, sock: socket.socket, address):
        self.sock = sock
        self.address = address
        self.queue: collections.deque[bytes] = collections.deque()
        self.condition = threading.Condition()
        self.closed = False
        self.dropped = 0
        self.sock.settimeout(0.25)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def enqueue(self, frame: bytes) -> None:
        with self.condition:
            if self.closed:
                return
            if len(self.queue) >= CLIENT_QUEUE_FRAMES:
                self.queue.popleft()
                self.dropped += 1
            self.queue.append(frame)
            self.condition.notify()

    def _run(self) -> None:
        try:
            while True:
                with self.condition:
                    while not self.queue and not self.closed:
                        self.condition.wait(timeout=0.5)
                    if self.closed:
                        break
                    frame = self.queue.popleft()
                self.sock.sendall(frame)
        except OSError:
            pass
        finally:
            self.close()

    def close(self) -> None:
        with self.condition:
            if self.closed:
                return
            self.closed = True
            self.condition.notify_all()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


class ClientHub:
    def __init__(self, port: int, max_clients: int = MAX_USB_CLIENTS):
        self.port = port
        self.max_clients = max_clients
        self.clients: list[ClientQueue] = []
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.server.bind(("127.0.0.1", port))
            self.server.listen(max_clients)
            self.server.setblocking(False)
        except OSError as error:
            self.server.close()
            if error.errno in (98, 10048):
                raise UsbError(f"TCP port {port} is occupied; choose another --port") from error
            raise UsbError(f"Cannot listen on 127.0.0.1:{port}: {error}") from error

    def accept_clients(self) -> None:
        self.clients = [client for client in self.clients if not client.closed]
        while True:
            try:
                client_sock, address = self.server.accept()
            except BlockingIOError:
                return
            except OSError:
                return
            if len(self.clients) >= self.max_clients:
                client_sock.close()
                print(f"TCP client limit {self.max_clients}; rejected {address}", file=sys.stderr)
                continue
            self.clients.append(ClientQueue(client_sock, address))
            print(f"ROS TCP client connected: {address[0]}:{address[1]}", flush=True)

    def broadcast(self, frame: dict[str, Any]) -> None:
        self.accept_clients()
        payload = (json.dumps(frame, separators=(",", ":"), allow_nan=False) + "\n").encode()
        if len(payload) > MAX_JSON_LINE_BYTES:
            raise ProtocolError("Outgoing scan exceeds the 16 KiB line limit")
        for client in self.clients:
            client.enqueue(payload)

    @property
    def dropped(self) -> int:
        return sum(client.dropped for client in self.clients)

    def close(self) -> None:
        try:
            self.server.close()
        except OSError:
            pass
        for client in self.clients:
            client.close()


def _wait_stream_ready(link: JsonLink) -> None:
    link.send("stream ros")
    ack = link.wait_ack("stream_ros", 3.0)
    if ack.get("ok") is not True:
        raise UsbError("Firmware rejected stream ros")


def _stop_and_disable_stream(link: JsonLink) -> None:
    try:
        link.send("stop")
        ack = link.wait_ack("stop", 1.5)
        if ack.get("ok") is not True:
            print("Firmware did not confirm STOP", file=sys.stderr)
    except (OSError, UsbError, ProtocolError) as error:
        print(f"STOP command could not be confirmed: {error}; firmware watchdog remains active",
              file=sys.stderr)
    try:
        link.send("stream off")
        link.wait_ack("stream_off", 1.0)
    except (OSError, UsbError, ProtocolError):
        pass


def _prepare_live(link: JsonLink, start_requested: bool,
                  expected_board: str) -> tuple[dict[str, Any], dict[str, Any]]:
    hello, status = link.hello_and_status()
    if start_requested:
        check_start_safety(hello, status, expected_board)
    elif status["motor"] != "STOP":
        print(f"Motor is {status['motor']} on connection; sending STOP before serve/stream.",
              file=sys.stderr)
        link.send("stop")
        ack = link.wait_ack("stop", 2.0)
        if ack.get("ok") is not True:
            raise UsbError("Could not confirm STOP before starting the host stream")
    _wait_stream_ready(link)
    return hello, status


def _start_motor(link: JsonLink) -> None:
    link.send("start")
    ack = link.wait_ack("start", 3.0)
    if ack.get("ok") is not True or ack.get("motor") != "RUN":
        raise UsbError("Firmware rejected explicit motor start")


def _scan_summary(scan: dict[str, Any], angles: list[int]) -> str:
    samples = []
    for angle in angles:
        value = scan["ranges_mm"][angle]
        samples.append(f"{angle}°={'invalid' if value == 0 else str(value) + 'mm'}")
    return (
        f"seq={scan['seq']} valid={scan['valid_points']}/360 "
        f"sensor_invalid={scan['invalid_points']} missing={scan['missing_points']} "
        f"rate={scan['scan_hz']:.2f}Hz coverage={scan['coverage']:.1%} "
        f"checksum={scan['checksum_errors']} drops={scan['dropped_scans']} "
        + " ".join(samples)
    )


def _report_capture_outcome(writer: CaptureWriter | None) -> bool:
    if writer is None:
        return False
    diagnostic = writer.diagnostics
    if not diagnostic["enabled"]:
        return False
    problems = []
    if diagnostic["dropped_scans"]:
        problems.append(
            f"dropped {diagnostic['dropped_scans']} scan(s) from the oldest-first queue"
        )
    if diagnostic["error"]:
        problems.append(diagnostic["error"])
    if diagnostic["pending"]:
        problems.append(f"{diagnostic['pending']} scan(s) still pending")
    if problems:
        print("Capture incomplete: " + "; ".join(problems), file=sys.stderr, flush=True)
        return True
    return False


def _angles(value: str) -> list[int]:
    try:
        angles = [int(item.strip()) for item in value.split(",")]
    except ValueError as error:
        raise argparse.ArgumentTypeError("angles must be comma-separated degrees") from error
    if not angles or any(not 0 <= angle <= 359 for angle in angles):
        raise argparse.ArgumentTypeError("angles must be in 0..359 degrees")
    return angles


def run_stream(args) -> int:
    writer = None
    result = 0
    try:
        with contextlib.ExitStack() as stack:
            port = stack.enter_context(open_port(args))
            link = JsonLink(port)
            hello, status = _prepare_live(link, args.start, args.expected_board)
            stack.callback(_stop_and_disable_stream, link)
            print(
                f"Firmware {hello['firmware']} board={hello['target_board']} "
                f"MAC={hello['mac']} model={hello['lidar_model']} motor={status['motor']}"
            )
            if args.start:
                _start_motor(link)
            heartbeat = Heartbeat(link)
            heartbeat.start()
            stack.callback(heartbeat.stop)
            writer = stack.enter_context(CaptureWriter(args.record_jsonl, args.record_csv))
            started = time.monotonic()
            deadline = started + args.seconds if args.seconds > 0 else None
            next_print = 0.0
            frames = 0
            last_scan: dict[str, Any] | None = None
            try:
                while deadline is None or time.monotonic() < deadline:
                    heartbeat.check()
                    now = time.monotonic()
                    message = link.read_message(0.1)
                    if not message or message.get("type") != "scan":
                        continue
                    scan = validate_scan(message)
                    frames += 1
                    last_scan = scan
                    writer.write_scan(scan, "live")
                    if now >= next_print:
                        if args.all_angles:
                            print(f"SCAN {_scan_summary(scan, [0, 90, 180, 270])}")
                            for angle, value in enumerate(scan["ranges_mm"]):
                                print(f"{angle:03d}° {value if value else 'invalid'} mm")
                        else:
                            print("SCAN " + _scan_summary(scan, args.angles))
                        next_print = now + 1.0 / args.max_print_hz
            except KeyboardInterrupt:
                print("Ctrl-C: stopping LiDAR and leaving motor STOP.")
            elapsed = max(0.001, time.monotonic() - started)
            if last_scan is None:
                print("No complete valid scan received from the firmware.", file=sys.stderr)
                result = 2
            else:
                print(f"Stream ended: scans_received={frames}, duration_s={elapsed:.2f}, final_seq={last_scan['seq']}")
    finally:
        capture_incomplete = _report_capture_outcome(writer)
    return 3 if capture_incomplete and result == 0 else result


def run_serve(args) -> int:
    writer = None
    result = 0
    try:
        with contextlib.ExitStack() as stack:
            port = stack.enter_context(open_port(args))
            link = JsonLink(port)
            hello, status = link.hello_and_status()
            if args.start:
                check_start_safety(hello, status, args.expected_board)
            elif status["motor"] != "STOP":
                link.send("stop")
                ack = link.wait_ack("stop", 2.0)
                if ack.get("ok") is not True:
                    raise UsbError("Reconnect safety STOP was not confirmed")
            hub = ClientHub(args.port_tcp, args.max_clients)
            stack.callback(hub.close)
            _wait_stream_ready(link)
            stack.callback(_stop_and_disable_stream, link)
            print(
                f"Listening 127.0.0.1:{args.port_tcp}; board={hello['target_board']} "
                f"firmware={hello['firmware']}; motor={'explicit start requested' if args.start else 'STOP'}"
            )
            if args.start:
                _start_motor(link)
            heartbeat = Heartbeat(link)
            heartbeat.start()
            stack.callback(heartbeat.stop)
            writer = stack.enter_context(CaptureWriter(args.record_jsonl, args.record_csv))
            deadline = time.monotonic() + args.seconds if args.seconds > 0 else None
            next_report = time.monotonic() + 1.0
            frames = 0
            last_scan: dict[str, Any] | None = None
            try:
                while deadline is None or time.monotonic() < deadline:
                    heartbeat.check()
                    now = time.monotonic()
                    hub.accept_clients()
                    message = link.read_message(0.08)
                    if message and message.get("type") == "scan":
                        scan = validate_scan(message)
                        frames += 1
                        last_scan = scan
                        writer.write_scan(scan, "live")
                        outgoing = dict(scan)
                        outgoing["capture_source"] = "live"
                        outgoing["bridge_received_monotonic_ns"] = time.monotonic_ns()
                        hub.broadcast(outgoing)
                    if now >= next_report:
                        if last_scan is None:
                            print(f"serve alive scans=0 clients={len(hub.clients)}", flush=True)
                        else:
                            print(
                                f"serve scans={frames} latest_seq={last_scan['seq']} "
                                f"valid={last_scan['valid_points']}/360 "
                                f"rate={last_scan['scan_hz']:.2f}Hz clients={len(hub.clients)} "
                                f"client_drops={hub.dropped}", flush=True
                            )
                        next_report = now + 1.0
            except KeyboardInterrupt:
                print("Ctrl-C: stopping bridge and leaving motor STOP.")
            print(f"Bridge ended: scans_received={frames}; final_motor_state=STOP")
            if frames == 0:
                result = 2
    finally:
        capture_incomplete = _report_capture_outcome(writer)
    return 3 if capture_incomplete and result == 0 else result


def run_probe(args) -> int:
    with open_port(args) as port:
        link = JsonLink(port)
        link.send("hello")
        hello = validate_hello(link.wait_for("hello", 3.0))
        print(json.dumps(hello, ensure_ascii=False, indent=2))
        print("Probe completed without sending a motor-start command.")
    return 0


def run_status(args) -> int:
    with open_port(args) as port:
        link = JsonLink(port)
        hello, status = link.hello_and_status()
        print(f"board={hello['target_board']} firmware={hello['firmware']} MAC={hello['mac']}")
        print(json.dumps(status, ensure_ascii=False, indent=2))
    return 0


def run_stop(args) -> int:
    with open_port(args) as port:
        link = JsonLink(port)
        link.send("hello")
        validate_hello(link.wait_for("hello", 3.0))
        link.send("stop")
        ack = link.wait_ack("stop", 2.0)
        if ack.get("ok") is not True or ack.get("motor") != "STOP":
            raise UsbError("Firmware did not confirm motor STOP")
        print("Firmware acknowledged motor=STOP")
    return 0


def load_replay(path_text: str) -> list[dict[str, Any]]:
    path = Path(path_text).expanduser()
    frames: list[dict[str, Any]] = []
    try:
        with path.open("r", encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, start=1):
                if len(line.encode("utf-8")) > MAX_JSON_LINE_BYTES:
                    raise ProtocolError(f"{path}:{line_number}: record exceeds 16 KiB")
                try:
                    record = json.loads(line)
                except json.JSONDecodeError as error:
                    raise ProtocolError(f"{path}:{line_number}: malformed JSON: {error}") from error
                if not isinstance(record, dict):
                    continue
                frame = record.get("frame", record)
                if not isinstance(frame, dict) or frame.get("type") != "scan":
                    continue
                frames.append(validate_scan(frame))
    except OSError as error:
        raise UsbError(f"Cannot read replay file {path}: {error}") from error
    if not frames:
        raise UsbError(f"Replay file {path} contains no valid LDS02RR scans")
    return frames


def prepare_replay_frame(
    recorded_frame: dict[str, Any],
    replay_boot_id: int,
    replay_seq: int,
    replay_pass: int,
    received_monotonic_ns: int | None = None,
) -> dict[str, Any]:
    """Keep the recording identity while using a monotonic replay session identity."""
    if not 0 <= replay_boot_id <= 0xFFFFFFFF:
        raise ValueError("replay_boot_id must be uint32")
    if not 0 <= replay_seq <= 0xFFFFFFFF:
        raise ValueError("replay_seq must be uint32")
    if replay_pass < 1:
        raise ValueError("replay_pass must be positive")
    source = validate_scan(recorded_frame)
    frame = dict(source)
    frame["recorded_boot_id"] = source["boot_id"]
    frame["recorded_seq"] = source["seq"]
    frame["replay_pass"] = replay_pass
    frame["boot_id"] = replay_boot_id
    frame["seq"] = replay_seq
    frame["capture_source"] = "replay"
    frame["bridge_received_monotonic_ns"] = (
        time.monotonic_ns() if received_monotonic_ns is None else received_monotonic_ns
    )
    return frame


def run_replay(args) -> int:
    frames = load_replay(args.input)
    recorded_boot_ids = {frame["boot_id"] for frame in frames}
    replay_boot_id = secrets.randbits(32)
    while replay_boot_id in recorded_boot_ids:
        replay_boot_id = secrets.randbits(32)
    hub = ClientHub(args.port_tcp, args.max_clients)
    print(
        f"REPLAY source={Path(args.input).name} scans={len(frames)} "
        f"TCP=127.0.0.1:{args.port_tcp} speed={args.speed:g}x"
    )
    index = 0
    replay_seq = 1
    replay_pass = 1
    try:
        while True:
            hub.accept_clients()
            if args.wait_for_client and not hub.clients:
                time.sleep(0.05)
                continue
            recorded_frame = frames[index]
            scan = prepare_replay_frame(
                recorded_frame, replay_boot_id, replay_seq, replay_pass
            )
            hub.broadcast(scan)
            replay_seq = (replay_seq + 1) & 0xFFFFFFFF
            delay = max(
                0.001,
                recorded_frame["scan_time_us"] / 1_000_000.0 / args.speed,
            )
            index += 1
            if index >= len(frames):
                if not args.loop:
                    break
                index = 0
                replay_pass += 1
            deadline = time.monotonic() + delay
            while time.monotonic() < deadline:
                hub.accept_clients()
                time.sleep(min(0.02, deadline - time.monotonic()))
    except KeyboardInterrupt:
        print("Replay interrupted.")
    finally:
        hub.close()
    print("Replay ended; records were labelled capture_source=replay.")
    return 0


def parse_args(argv: list[str] | None = None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--port", help="PC pyserial port (for example COM10); omit in Termux")
    parser.add_argument("--device", help="Termux USB path from devices; required when multiple are listed")
    parser.add_argument("--expected-board", default="ORC_K2",
                        help="board identity required before --start")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("devices", help="List Android USB devices or PC serial ports")
    commands.add_parser("probe", help="Read firmware hello; never starts the motor")
    commands.add_parser("status", help="Read board identity and current motor/safety status")
    commands.add_parser("stop", help="Send motor STOP after checking the firmware protocol")

    stream = commands.add_parser("stream", help="Print live scan summaries; STOP on exit")
    stream.add_argument("--start", action="store_true", help="explicitly start after board/status checks")
    stream.add_argument("--seconds", type=float, default=10.0,
                        help="maximum live duration; 0 runs until Ctrl-C")
    stream.add_argument("--angles", type=_angles, default=[0, 90, 180, 270],
                        help="comma-separated sample angles to print")
    stream.add_argument("--all-angles", action="store_true",
                        help="print 360 ranges for each display-eligible scan")
    stream.add_argument("--max-print-hz", type=float, default=1.0,
                        help="limit verbose scan output; acquisition remains full rate")
    stream.add_argument("--record-jsonl", help="capture labelled live records as JSONL")
    stream.add_argument("--record-csv", help="capture labelled angle/range rows as CSV")

    serve = commands.add_parser("serve", help="Bridge USB scans to localhost TCP NDJSON")
    serve.add_argument("--start", action="store_true", help="explicitly start after board/status checks")
    serve.add_argument("--seconds", type=float, default=0.0,
                       help="maximum bridge duration; 0 runs until Ctrl-C")
    serve.add_argument("--tcp-port", dest="port_tcp", type=int, default=8769,
                       help="localhost port consumed by the ROS node")
    serve.add_argument("--max-clients", type=int, default=MAX_USB_CLIENTS)
    serve.add_argument("--record-jsonl", help="capture labelled live records as JSONL")
    serve.add_argument("--record-csv", help="capture labelled angle/range rows as CSV")

    full = commands.add_parser(
        "serve-full",
        help="relay one authenticated binary CDC stream to one private AF_UNIX client",
    )
    full.add_argument("--socket-name", default="full-usb.sock",
                      help="single socket name under $TMPDIR/agv/")
    full.add_argument("--observer-timeout", type=float, default=1.0,
                      help="close USB when the ROS observer heartbeat expires")

    replay = commands.add_parser("replay", help="Replay a labelled JSONL capture to localhost")
    replay.add_argument("--input", required=True, help="live JSONL capture file")
    replay.add_argument("--tcp-port", dest="port_tcp", type=int, default=8769)
    replay.add_argument("--speed", type=float, default=1.0,
                        help="playback speed multiplier")
    replay.add_argument("--loop", action="store_true", help="replay until Ctrl-C")
    replay.add_argument("--wait-for-client", action="store_true",
                        help="wait for the ROS TCP client before sending records")
    replay.add_argument("--max-clients", type=int, default=MAX_USB_CLIENTS)

    return parser.parse_args(argv)


def run_devices() -> int:
    if is_termux():
        print("\n".join(termux_devices()))
        print("Select the ESP32-S3 path with --device PATH if more than one is listed.")
        return 0
    list_pc_ports()
    print("Use --port COMx before the command. Selection is explicit; no VID/PID auto-pick.")
    return 0


def main(argv: list[str] | None = None, callback: bool = False) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv == ["--usb-callback"]:
        callback = True
        try:
            argv = json.loads(os.environ.get("LIDAR_USB_ARGS", "[]"))
        except json.JSONDecodeError as error:
            raise UsbError("Invalid callback argument list") from error
    args = parse_args(argv)
    if args.command == "devices":
        return run_devices()
    if args.command == "replay":
        if args.speed <= 0 or not math.isfinite(args.speed):
            raise ValueError("replay --speed must be finite and positive")
        if not 1 <= args.max_clients <= 16:
            raise ValueError("--max-clients must be 1..16")
        return run_replay(args)

    if is_termux() and not args.port and os.environ.get("TERMUX_USB_FD") is None:
        return request_termux_fd(args, argv)
    if args.command == "probe":
        return run_probe(args)
    if args.command == "status":
        return run_status(args)
    if args.command == "stop":
        return run_stop(args)
    if args.command == "stream":
        if args.seconds < 0 or not math.isfinite(args.seconds):
            raise ValueError("--seconds must be finite and non-negative")
        if args.max_print_hz <= 0 or not math.isfinite(args.max_print_hz):
            raise ValueError("--max-print-hz must be finite and positive")
        return run_stream(args)
    if args.command == "serve":
        if args.seconds < 0 or not math.isfinite(args.seconds):
            raise ValueError("--seconds must be finite and non-negative")
        if not 1 <= args.port_tcp <= 65535:
            raise ValueError("--tcp-port must be 1..65535")
        if not 1 <= args.max_clients <= 16:
            raise ValueError("--max-clients must be 1..16")
        try:
            return run_serve(args)
        except UsbDisconnected as error:
            print(f"USB disconnected: {error}; firmware watchdog will STOP the motor", file=sys.stderr)
            if callback and is_termux():
                return 75
            raise
    if args.command == "serve-full":
        if not math.isfinite(args.observer_timeout) or args.observer_timeout <= 0:
            raise ValueError("--observer-timeout must be finite and positive")
        return run_serve_full(args)
    raise UsbError(f"Unsupported command {args.command}")


def cli():
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, UsbError, ProtocolError, ValueError) as error:
        print(f"lidar_usb: {error}", file=sys.stderr)
        raise SystemExit(1)




if __name__ == "__main__":
    cli()
