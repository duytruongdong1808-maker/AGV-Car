"""Local USB/Wi-Fi LiDAR bridge. Uses Python stdlib + the installed pyserial."""
import argparse
import copy
import os
import sys
from collections import deque
import json
from pathlib import Path
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import serial
from serial.tools import list_ports
from .protocol import (ProtocolError, ORC_K2_FIRMWARE, ORC_K2_CONTROL_REVISION,
                       orc_identity_matches,
                       validate_hello, validate_status, validate_scan, check_start_safety,
                       sequence_delta, orc_power_allowed)
from .usb_bridge import (
    ClientHub,
    CaptureWriter,
    Heartbeat,
    UsbError,
    _report_capture_outcome,
    load_replay,
    prepare_replay_frame,
)

HERE = Path(__file__).resolve().parent
ROBOT_SILENCE_S = 6.0

STOP_MESSAGES = {
    "startup_timeout": "Auto-stopped: no valid LiDAR packet received within 7 seconds. Check motor power, sensor 5 V power, and TX → D6/GPIO9 (white wire on D5/D6).",
    "packet_timeout": "Auto-stopped: no LiDAR packets for more than 1.5 seconds.",
    "target_speed_not_reached": "Auto-stopped: scan speed did not reach the threshold within 10 seconds.",
    "overspeed": "Auto-stopped: at least 3 fresh measurement packets reported over 6.5 Hz across at least 300 ms; check motor speed and the 115200 baud UART link.",
    "host_heartbeat_timeout": "Auto-stopped: host heartbeat lost.",
    "pwm_feedback_fault": "Auto-stopped: incorrect feedback on PWM D5/GPIO8 (yellow D5/D6 wire) to the TB6612.",
    "hardware_interlock": "Stopped by a hardware interlock or the control task.",
    "host_stop": "Hub confirmed the motor stopped at the user’s request.",
    "ps4_toggle_off": "LiDAR stopped using the PS4 Circle button.",
    "ps4_disconnected": "LiDAR auto-stopped because the PS4 controller disconnected.",
}


def motor_status_message(status):
    if (status.get("target_board") == "ORC_K2" and
            status.get("firmware") == ORC_K2_FIRMWARE and
            (type(status.get("firmware_control_revision")) is not int or
             status.get("firmware_control_revision") != ORC_K2_CONTROL_REVISION)):
        return (
            "LiDAR motor locked: firmware requires control revision 3 (D5/D6 + TB6612). "
            "Flash the latest ORC_K2 firmware, reconnect, and confirm "
            "firmware_control_revision=3 in hello/status."
        )
    if status.get("motor") == "STOP" and status.get("stop_reason") in STOP_MESSAGES:
        return STOP_MESSAGES[status["stop_reason"]]
    if not orc_power_allowed(status):
        return "LiDAR motor locked: power is unverified or the bench profile is invalid."
    if status.get("motor_bench_override") is True:
        percent = round(status["max_duty"] * 100)
        if status.get("motor_control") == "pid":
            return f"TB6612 BENCH TEST · PID {status.get('target_hz', 5):g} Hz (recommended 5–6 Hz) · ceiling {percent}% PWM; motor power is unverified."
        mode = "fixed" if status.get("motor_control") == "fixed_full" else "maximum"
        return f"TB6612 BENCH TEST · {mode} {percent}% PWM; motor power is unverified."
    return "ORC_K2 connected. Press Start scan."


class RadarBridge:
    def __init__(self, hub=None, writer=None):
        self.hub = hub
        self.writer = writer
        self.hello = None
        self.replay_mode = False
        self.robot_address = None
        self.last_boot = None
        self.wifi_scan_times = deque(maxlen=32)
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.write_lock = threading.RLock()
        self.serial = None
        self.thread = None
        self.exit = threading.Event()
        self.port = ""
        self.connected = False
        self.validated = False
        self.connecting = False
        self.status = {}
        self.ranges = [0] * 360
        self.seen_ms = [0] * 360
        self.frame_seq = 0
        self.frames = 0
        self.last_scan_quality = None
        self.last_data_ms = 0
        self.last_angle = 0
        self.mode = "none"
        self.error = ""
        self.message = "Select a USB port, then connect."
        self.last_client = time.monotonic()
        self.rates = deque()
        self.recent = deque(maxlen=40)
        self.stop_reason = ""
        self.command_generation = secrets.randbits(31)
        self.session_id = secrets.token_hex(8)
        self.command_pending = None
        self.command_error = ""
        self.command_deadline = 0.0
        self.command_started_at = 0.0
        self.command_issued = False
        self.command_status_baseline = 0
        self.command_expected_motor = None
        self.status_counter = 0
        self.last_status_at = None

    @staticmethod
    def ports():
        return [{"port": p.device, "description": p.description,
                 "native_usb": any(vid in p.hwid.upper() for vid in ("303A:1001", "303A:4001"))}
                for p in list_ports.comports()]

    def touch(self):
        self.last_client = time.monotonic()

    def connect(self, port):
        with self.lifecycle_lock:
            self._connect(port)

    def _connect(self, port):
        if self.replay_mode:
            raise ValueError("Replay does not open USB or control the motor.")
        if not isinstance(port, str):
            raise ValueError("Invalid USB port.")
        normalized = os.path.normcase(os.path.realpath(port))
        available = {os.path.normcase(os.path.realpath(p.device)) for p in list_ports.comports()}
        if normalized not in available:
            raise ValueError("Port not found: " + port + ".")
        with self.lock:
            if self.connected and self.port.upper() == port.upper():
                return
        self.disconnect()
        device = serial.Serial()
        if os.name == "posix":
            device.exclusive = True
        device.port = port
        device.baudrate = 115200
        device.timeout = 0.08
        device.write_timeout = 0.5
        device.dtr = True
        device.rts = False
        try:
            device.open()
        except serial.SerialException as error:
            raise ValueError("Unable to open " + port +
                             ". Close the serial monitor with Ctrl+C, then try again.") from error
        self.exit.clear()
        self._set_connection(device, port)
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        self._write("stop")
        self._write("hello")
        self._write("status")

    def connect_robot(self, host: str, port: int = 8770) -> None:
        with self.lifecycle_lock:
            if self.replay_mode:
                raise ValueError("Replay does not open a robot link or control the motor.")
            if not isinstance(host, str) or not host.strip():
                raise ValueError("Invalid robot host.")
            if type(port) is not int or not 1 <= port <= 65535:
                raise ValueError("Invalid robot TCP port.")
            if self.robot_address == (host, port) and self.thread and self.thread.is_alive():
                return
            self.disconnect()
            self.robot_address = (host, port)
            self.port = f"{host}:{port}"
            self.error = ""
            self.connecting = True
            self.exit.clear()
            self.thread = threading.Thread(target=self._robot_reader, daemon=True)
            self.thread.start()

    def _robot_reader(self):
        host, port = self.robot_address
        while not self.exit.is_set():
            with self.lock:
                self.connecting = True
            try:
                device = serial.serial_for_url(
                    f"socket://{host}:{port}", timeout=0.08, write_timeout=0.5)
                if self.exit.is_set():
                    device.close()
                    return
                self._set_connection(device, f"{host}:{port}")
                self._reader()
            except (OSError, serial.SerialException) as error:
                with self.lock:
                    self.error = (f"Unable to connect to robot {host}:{port}: {error}. "
                                  "If the host does not resolve, use an IP address. Retrying in 2 s.")
                    self.connected = self.validated = self.connecting = False
            if self.exit.wait(2):
                return

    def _set_connection(self, device, port):
        with self.lock:
            self.serial = device
            self.port = port
            self.connected = True
            self.connecting = True
            self.validated = False
            self.status = {}
            self.last_status_at = None
            self.hello = None
            self.last_boot = None
            self.wifi_scan_times.clear()
            self.ranges = [0] * 360
            self.seen_ms = [0] * 360
            self.last_data_ms = 0
            self.frames = 0
            self.last_scan_quality = None
            self.mode = "none"
            self.error = ""
            self.command_error = ""
            self.stop_reason = ""
            self.message = "Checking the LiDAR board..."
            self.rates.clear()
            self.touch()

    def _write(self, command):
        with self.write_lock:
            device = self.serial
            if device and device.is_open:
                device.write((command + "\n").encode("ascii"))

    def send(self, command):
        self._write(command)

    def command(self, action, expected_generation=None):
        self.touch()
        if action not in ("start", "stop"):
            raise ValueError("Unsupported command.")
        if self.replay_mode:
            raise ValueError("Replay does not control the motor.")
        with self.lock:
            now = time.monotonic()
            self._expire_command_locked(now)
            if not self.connected or not self.validated:
                raise ValueError("Connect and validate the board before controlling the motor.")
            if action == "start":
                if type(expected_generation) is not int:
                    raise ValueError("START requires the current command_generation from /api/state.")
                if expected_generation != self.command_generation:
                    raise ValueError("LiDAR state has changed. Refresh the state, then try again.")
                if not self._status_fresh_locked(now):
                    raise ValueError("Firmware status is stale. Wait for fresh status before starting the motor.")
                if self.command_pending:
                    raise ValueError("Waiting for confirmation of the previous motor command.")
                if self.command_error:
                    raise ValueError("The previous command has an unknown outcome. Send STOP and wait for confirmation before trying START.")
                try:
                    check_start_safety(self.hello or {}, dict(self.status), "ORC_K2")
                except ProtocolError as error:
                    raise ValueError(str(error)) from error
            # STOP deliberately ignores status age and an older pending command.
            self.command_generation += 1
            generation = self.command_generation
            self.command_pending = action
            self.command_error = ""
            self.command_started_at = now
            self.command_issued = False
            self.command_deadline = now + 3.0
            self.command_expected_motor = "RUN" if action == "start" else "STOP"
            if action == "start":
                self.stop_reason = ""
                self.message = "START sent; waiting for the board to confirm RUN."
            else:
                self.message = "STOP sent; waiting for the board to confirm STOP."
        try:
            # A STOP that advances the generation while START waits for the
            # serial lock prevents that older START from being written late.
            with self.write_lock:
                with self.lock:
                    if (generation != self.command_generation or
                            self.command_pending != action):
                        raise ValueError("Command superseded by a newer command; the old command was not sent.")
                self._write(action)
                with self.lock:
                    if (generation == self.command_generation and
                            self.command_pending == action):
                        self.command_issued = True
                        self.command_started_at = time.monotonic()
                        self.command_status_baseline = self.status_counter
                self._write("status")
        except (OSError, serial.SerialException, ValueError) as error:
            with self.lock:
                if generation == self.command_generation and self.command_pending == action:
                    self.command_pending = None
                    self.command_deadline = 0.0
                    self.command_issued = False
                    self.command_expected_motor = None
                    self.command_error = (
                        "Motor state is unknown after a command send error: " + str(error)
                    )
                    self.message = self.command_error
            raise
        return {"command_generation": generation, "command_pending": action}

    def _status_fresh_locked(self, now):
        return (self.connected and self.last_status_at is not None and
                0 <= now - self.last_status_at <= 2.5)

    def _expire_command_locked(self, now):
        if self.command_pending and now >= self.command_deadline:
            action = self.command_pending
            self.command_pending = None
            self.command_deadline = 0.0
            self.command_generation += 1
            self.command_error = (
                f"No confirmation for {action.upper()} after 3 seconds; "
                "motor state is unknown. Check status before trying again."
            )
            self.message = self.command_error

    def _invalidate_command_locked(self, reason=""):
        pending = self.command_pending
        self.command_generation += 1
        self.command_pending = None
        self.command_deadline = 0.0
        self.command_started_at = 0.0
        self.command_issued = False
        self.command_status_baseline = self.status_counter
        self.command_expected_motor = None
        if pending and reason:
            self.command_error = f"{reason} Motor state is unknown."

    def _confirm_command_status_locked(self, status):
        if (self.command_issued and self.command_expected_motor and
                self.status_counter > self.command_status_baseline and
                status.get("motor") == self.command_expected_motor):
            self.command_pending = None
            self.command_deadline = 0.0
            self.command_issued = False
            self.command_expected_motor = None
            self.command_error = ""
            self.message = "Firmware status confirmed motor " + status["motor"] + "."
            return True
        return False

    def _handle_command_ack(self, obj):
        with self.lock:
            ack_status = dict(obj, type="status")
            try:
                validate_status(ack_status)
            except ProtocolError:
                return
            if (ack_status.get("target_board") != "ORC_K2" or
                    ack_status.get("firmware") != ORC_K2_FIRMWARE or
                    not orc_identity_matches(ack_status)):
                return
            self.status = ack_status
            self.last_status_at = time.monotonic()
            if self.hello:
                self.validated = True
                self.connecting = False
            action = obj.get("command")
            expected_motor = "RUN" if action == "start" else "STOP"
            if (not self.command_issued or self.command_pending != action or
                    action not in ("start", "stop")):
                return
            if obj.get("ok") is False:
                detail = str(obj.get("stop_reason", "command rejected"))
                self.command_pending = None
                self.command_deadline = 0.0
                self.command_issued = False
                self.command_expected_motor = None
                self.command_error = (
                    f"Hub rejected {action.upper()}: {detail}. "
                    "Check motor state before trying again."
                )
                self.message = self.command_error
            elif obj.get("ok") is True and obj.get("motor") == expected_motor:
                self.command_pending = None
                self.command_deadline = 0.0
                self.command_issued = False
                self.command_expected_motor = None
                self.command_error = ""
                self.message = "Hub confirmed motor " + expected_motor + "."

    def disconnect(self):
        with self.lifecycle_lock:
            self._disconnect()

    def _disconnect(self):
        with self.lock:
            self._invalidate_command_locked("Disconnected while waiting for command confirmation.")
            self.last_status_at = None
        device = self.serial
        if device and device.is_open:
            try:
                self._write("stop")
                self._write("stream off")
            except (OSError, serial.SerialException):
                pass
        self.exit.set()
        thread = self.thread
        if thread and thread is not threading.current_thread():
            # pyserial's socket open can take up to five seconds.
            thread.join(timeout=6 if self.robot_address else 1.5)
        if device and device.is_open:
            device.close()
        if thread and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=0.5)
            if thread.is_alive():
                with self.lock:
                    self.connected = self.validated = False
                raise ValueError("USB reader has not stopped; a new connection cannot be opened yet.")
        with self.lock:
            self.serial = None
            self.connected = False
            self.validated = False
            self.connecting = False
            self.robot_address = None
            self.message = "USB disconnected; STOP requested, with no confirmation after disconnect."

    def _accept_scan(self, scan, source):
        scan = validate_scan(scan)
        if source == "live" and scan["target_board"] != "ORC_K2":
            raise ProtocolError("Live scan does not match the ORC_K2 profile")
        quality_fields = (
            "packet_count", "missing_packets", "checksum_errors",
            "duplicate_packets", "out_of_order_packets",
            "valid_points", "invalid_points", "missing_points", "coverage", "dropped_scans",
        )
        scan_quality = {field: scan[field] for field in quality_fields}
        received_ns = time.monotonic_ns()
        backlog_ns = 0
        with self.lock:
            if self.last_boot == scan["boot_id"]:
                delta = sequence_delta(scan["seq"], self.frame_seq)
                if delta == 0 or delta >= 0x80000000:
                    return
            else:
                self.wifi_scan_times.clear()
            if source == "live" and self.robot_address:
                # A TCP burst can contain old scans. Compare elapsed host time
                # with ESP32 revolution boundaries, without synchronizing clocks.
                # A short window bounds drift and unsigned subtraction handles wrap.
                end_us = (scan["start_us"] + scan["scan_time_us"]) & 0xFFFFFFFF
                for host_ns, device_us in self.wifi_scan_times:
                    elapsed_ns = received_ns - host_ns
                    if elapsed_ns <= ROBOT_SILENCE_S * 1_000_000_000:
                        span_ns = ((end_us - device_us) & 0xFFFFFFFF) * 1000
                        backlog_ns = max(backlog_ns, elapsed_ns - span_ns)
                self.wifi_scan_times.append((received_ns, end_us))
            self.last_boot = scan["boot_id"]
            self.frame_seq = scan["seq"]
            self.last_angle = 359
            self.ranges = scan["ranges_mm"][:]
            self.last_scan_quality = scan_quality
            self.last_data_ms = int(time.time() * 1000)
            self.seen_ms = [self.last_data_ms if v else 0 for v in self.ranges]
            self.frames += 1
            self.mode = "full"
            self.rates.append((time.monotonic(), scan["valid_points"]))
            self.status.update(scan_hz=scan["scan_hz"], rpm=scan["scan_hz"] * 60)
        outgoing = dict(scan, capture_source=source, bridge_received_monotonic_ns=received_ns)
        if backlog_ns:
            outgoing["bridge_backlog_ns"] = backlog_ns
        if self.hub:
            self.hub.broadcast(outgoing)
        if self.writer:
            self.writer.write_scan(scan, source)

    def replay(self, path):
        frames = load_replay(path)
        with self.lock:
            self._invalidate_command_locked("Replay changed the data source.")
            self.command_error = ""
            self.last_status_at = None
        self.replay_mode = True
        self.connected = self.validated = True
        self.port = "REPLAY"
        self.status = dict(target_board=frames[0]["target_board"], firmware=frames[0]["firmware"],
                           motor="STOP", motor_power_validated=False)
        self.message = "REPLAY: recorded data; USB is not connected and the motor is not driven."
        self.exit.clear()
        def run():
            boot = secrets.randbits(32)
            seq = 1
            replay_pass = 1
            while not self.exit.is_set():
                for original in frames:
                    if self.exit.is_set():
                        return
                    scan = prepare_replay_frame(original, boot, seq, replay_pass)
                    self._accept_scan(scan, "replay")
                    seq = (seq + 1) & 0xffffffff
                    if self.exit.wait(original["scan_time_us"] / 1_000_000):
                        return
                replay_pass += 1
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def _reader(self):
        device = self.serial
        heartbeat = Heartbeat(self)
        heartbeat.start()
        began = time.monotonic()
        last_record_at = began
        heartbeat_at = 0
        last_stream_activity = None
        robot_stop_checked = False
        timeout_stop_sent = False
        pending = bytearray()
        try:
            if self.robot_address:
                self._write("hello")
                self._write("status")
            while not self.exit.is_set():
                heartbeat.check()
                now = time.monotonic()
                if not self.validated and now - began > 6:
                    raise ValueError("Hub has not returned compatible LDS02RR ORC_K2 hello/status.")
                if self.robot_address and self.validated and now - last_record_at > ROBOT_SILENCE_S:
                    raise UsbError("No LiDAR records received from the robot")
                if self.hub:
                    self.hub.accept_clients()
                if now - heartbeat_at >= 1:
                    # Priority STOP flushes queued commands in the MCU. Initial
                    # hello/status may be flushed with it, so repeat discovery.
                    if self.hello is None:
                        self._write("hello")
                    self._write("status")
                    heartbeat_at = now
                control_source = self.status.get("control_source")
                if (self.validated and self.status.get("motor") == "RUN" and
                        control_source != "ps4" and
                        now - self.last_client > 4 and not timeout_stop_sent):
                    self._write("stop")
                    timeout_stop_sent = True
                    with self.lock:
                        self.message = "Stop requested because the UI disconnected."
                elif now - self.last_client <= 4:
                    timeout_stop_sent = False
                raw = device.readline(16385)
                if not raw:
                    continue
                pending.extend(raw)
                if len(pending) > 16384:
                    raise ValueError("USB record exceeds the 16 KiB limit.")
                if not pending.endswith(b"\n"):
                    continue
                raw = bytes(pending)
                pending.clear()
                line = raw.decode("utf-8", errors="replace").strip()
                with self.lock:
                    self.recent.append(line[:400])
                if not line.startswith("{"):
                    continue  # Existing hub text telemetry is intentionally ignored.
                try:
                    obj = json.loads(line)
                except json.JSONDecodeError:
                    if self.validated:
                        raise  # Corruption after discovery still fails closed.
                    continue  # Discard an initial USB tail; bounded discovery retries.
                if not isinstance(obj, dict):
                    continue
                kind = obj.get("type")
                if kind == "hello":
                    hello = validate_hello(obj)
                    if (hello["target_board"] != "ORC_K2" or hello["lidar_model"] != "LDS02RR" or
                            hello.get("firmware") != ORC_K2_FIRMWARE or
                            not orc_identity_matches(hello)):
                        raise ValueError("Incorrect ORC_K2 v8 profile: Grove D6/GPIO9 RX, "
                                         "D5/GPIO8 PWM, external TB6612FNG.")
                    with self.lock:
                        self.hello = hello
                elif kind == "status":
                    status = validate_status(obj)
                    if (status.get("target_board") != "ORC_K2" or
                            status.get("firmware") != ORC_K2_FIRMWARE or
                            not orc_identity_matches(status)):
                        raise ValueError("Status does not match the ORC_K2 v8 profile, D6/GPIO9 RX, "
                                         "D5/GPIO8 PWM, TB6612FNG.")
                    status_at = time.monotonic()
                    if self.robot_address and self.hello and not robot_stop_checked:
                        if (status.get("motor") == "RUN" and
                                status.get("control_source") != "ps4"):
                            self._write("stop")
                        robot_stop_checked = True
                    with self.lock:
                        self.status = status
                        self.last_status_at = status_at
                        self.status_counter += 1
                        self._expire_command_locked(status_at)
                        if self.hello:
                            self.validated = True
                            self.connecting = False
                            self.stop_reason = status.get("stop_reason", "")
                            if self._confirm_command_status_locked(status):
                                pass
                            elif self.command_pending:
                                self.message = (
                                    "Sent " + self.command_pending.upper() +
                                    "; waiting for the board to confirm " +
                                    self.command_expected_motor + "."
                                )
                            elif self.command_error:
                                self.message = self.command_error
                            else:
                                self.message = motor_status_message(status)
                elif kind == "scan" and self.validated:
                    self._accept_scan(obj, "live")
                    last_stream_activity = now
                elif kind == "ack":
                    self._handle_command_ack(obj)
                if kind in ("hello", "status", "scan", "ack"):
                    last_record_at = time.monotonic()
                # STOP can flush queued commands. Renew the stream request if
                # a running motor reports status but no scan arrives.
                if self.validated and (
                    last_stream_activity is None or
                    (self.status.get("motor") == "RUN" and now - last_stream_activity >= 2.0)
                ):
                    self._write("stream ros")
                    last_stream_activity = now
        except (OSError, ValueError, ProtocolError, UsbError, serial.SerialException) as error:
            with self.lock:
                self.error = (f"Robot {self.port}: {error}. Retrying in 2 s."
                              if self.robot_address else str(error))
                if self.robot_address:
                    self.connected = self.validated = self.connecting = False
                    self.last_status_at = None
                self.message = "Connection lost; STOP state has not been confirmed."
        finally:
            heartbeat.stop()
            try:
                # A transport failure must not stop a PS4-owned mapping run.
                # Explicit disconnect and the UI watchdog still request STOP.
                if not self.robot_address:
                    self._write("stop")
                    self._write("stream off")
            except (OSError, serial.SerialException):
                pass
            if device and device.is_open:
                device.close()
            with self.lock:
                self._invalidate_command_locked(
                    "USB disconnected before the board confirmed the command."
                )
                self.last_status_at = None
                self.connected = self.validated = self.connecting = False

    def snapshot(self):
        now = time.monotonic()
        capture = self.writer.diagnostics if self.writer else {
            "dropped_scans": 0, "error": None, "pending": 0,
        }
        with self.lock:
            self._expire_command_locked(now)
            while self.rates and now - self.rates[0][0] > 1:
                self.rates.popleft()
            stamp = int(time.time() * 1000)
            points = [[i, mm, self.seen_ms[i]]
                      for i, mm in enumerate(self.ranges) if mm > 0]
            scan_quality = self.last_scan_quality
            status_age_ms = (
                max(0, int((now - self.last_status_at) * 1000))
                if self.last_status_at is not None and self.connected else None
            )
            status_fresh = (
                status_age_ms is not None and status_age_ms <= 2500 and
                self.connected and self.validated and not self.replay_mode
            )
            packets_complete = (scan_quality is not None and
                                scan_quality.get("packet_count") == 90 and
                                scan_quality.get("missing_packets") == 0 and
                                scan_quality.get("checksum_errors") == 0 and
                                scan_quality.get("duplicate_packets") == 0 and
                                scan_quality.get("out_of_order_packets") == 0)
            return dict(
                app="lds02rr-radar", connected=self.connected,
                link=("replay" if self.replay_mode else
                      "wifi" if self.robot_address else "usb") if self.connected else "none",
                session_id=self.session_id,
                capture_source="replay" if self.replay_mode else "live",
                capture_dropped_scans=capture["dropped_scans"],
                capture_error=capture["error"],
                capture_pending=capture["pending"],
                control_source=self.status.get("control_source", "none"),
                motor_bench_override=self.status.get("motor_bench_override") is True,
                motor_control=self.status.get("motor_control", "pid"),
                max_duty=self.status.get("max_duty", 0),
                target_hz=self.status.get("target_hz"),
                motor_locked=self.replay_mode or not orc_power_allowed(self.status),
                duty_raw=self.status.get("duty_raw"), pwm_hz=self.status.get("pwm_hz"),
                motor_port=self.status.get("motor_port"),
                motor_driver=self.status.get("motor_driver"),
                pwm_ready=self.status.get("pwm_ready"), pwm_fault=self.status.get("pwm_fault"),
                rx_bytes=self.status.get("rx_bytes"),
                measurement_packets=self.status.get("measurement_packets"),
                zero_speed_packets=self.status.get("zero_speed_packets"),
                rx_gpio_level=self.status.get("rx_gpio_level"),
                packet_usable_readings=self.status.get("packet_usable_readings"),
                packet_invalid_data_readings=self.status.get("packet_invalid_data_readings"),
                packet_strength_warnings=self.status.get("packet_strength_warnings"),
                packet_zero_distances=self.status.get("packet_zero_distances"),
                index_valid_transitions=self.status.get(
                    "index_valid_transitions", self.status.get("index_transitions")),
                index_transitions=self.status.get(
                    "index_transitions", self.status.get("index_valid_transitions")),
                index_invalid=self.status.get("index_invalid"),
                index_duplicates=self.status.get("index_duplicates"),
                index_backwards=self.status.get("index_backwards"),
                ros_dropped=self.status.get("ros_dropped"),
                last_run_duty_raw=self.status.get("last_run_duty_raw"),
                last_run_pwm_hz=self.status.get("last_run_pwm_hz"),
                connecting=self.connecting, ready=self.validated,
                status_fresh=status_fresh, status_age_ms=status_age_ms,
                command_generation=self.command_generation,
                command_pending=self.command_pending,
                command_error=self.command_error,
                port=self.port, firmware=self.status.get("firmware", ""),
                firmware_control_revision=self.status.get("firmware_control_revision"),
                source_revision=self.status.get("source_revision"),
                source_dirty=self.status.get("source_dirty"),
                source_dirty_known=self.status.get("source_dirty_known"),
                build_environment=self.status.get("build_environment"),
                source_fingerprint=self.status.get("source_fingerprint"),
                resources=copy.deepcopy(self.status.get("resources")),
                board=self.status.get('target_board', ''),
                pwm_gpio=self.status.get('pwm_gpio', ''),
                rx_gpio=self.status.get('rx_gpio', ''),
                motor=self.status.get("motor", "STOP"),
                scan_hz=float(self.status.get("scan_hz", 0)),
                rpm=float(self.status.get("rpm", 0)),
                total_scans=int(self.status.get("scans", 0)),
                frames=self.frames, sequence=self.frame_seq,
                last_scan_quality=dict(scan_quality) if scan_quality is not None else None,
                last_scan_packets_complete=packets_complete,
                valid_packets=int(self.status.get("valid_packets", 0)),
                checksum_errors=int(self.status.get("checksum_errors", 0)),
                stream_mode=self.mode, points=points,
                points_per_sec=sum(n for _, n in self.rates),
                last_angle=self.last_angle, server_time_ms=stamp,
                data_age_ms=stamp-self.last_data_ms if self.last_data_ms else None,
                message=self.message, error=self.error,
                stop_reason=self.stop_reason, recent_logs=list(self.recent))


def make_handler(bridge, token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def respond(self, code, data, kind="application/json; charset=utf-8"):
            body = json.dumps(data, ensure_ascii=False).encode("utf-8") \
                if isinstance(data, (dict, list)) else data
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self.valid_host():
                self.respond(403, {"error": "Invalid host."})
                return
            if self.path in ("/", "/index.html"):
                body = (HERE / "radar.html").read_text(encoding="utf-8")
                self.respond(200, body.replace("__RADAR_TOKEN__", token).encode("utf-8"),
                             "text/html; charset=utf-8")
            elif self.path == "/radarApi.js":
                body = (HERE / "radarApi.js").read_bytes()
                self.respond(200, body, "application/javascript; charset=utf-8")
            elif self.path == "/api/state":
                bridge.touch()
                self.respond(200, bridge.snapshot())
            elif self.path == "/api/ports":
                self.respond(200, bridge.ports())
            elif self.path == "/api/health":
                self.respond(200, {
                    "app": "lds02rr-radar",
                    "embed_protocol": "lds02rr-radar.v1",
                    "control_protocol": "lds02rr-radar-control.v2",
                })
            elif self.path == "/favicon.ico":
                self.respond(204, b"", "image/x-icon")
            else:
                self.respond(404, {"error": "Page not found."})

        def do_POST(self):
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin", "")
            if (not self.valid_host() or self.headers.get("X-Radar-Token") != token or
                    (origin and origin not in ("http://" + host,))):
                self.respond(403, {"error": "Invalid control request."})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096:
                    raise ValueError("Invalid request body.")
                obj = json.loads(self.rfile.read(size))
                if not isinstance(obj, dict):
                    raise ValueError("Invalid request.")
                if self.path == "/api/connect":
                    bridge.connect(obj.get("port", ""))
                elif self.path == "/api/disconnect":
                    bridge.disconnect()
                elif self.path == "/api/command":
                    result = bridge.command(
                        obj.get("action"), obj.get("expected_generation")
                    )
                    self.respond(200, {"ok": True, **result})
                    return
                else:
                    self.respond(404, {"error": "Unsupported request."})
                    return
                self.respond(200, {"ok": True})
            except (ValueError, OSError, ProtocolError, serial.SerialException) as error:
                self.respond(400, {"error": str(error)})

        def valid_host(self):
            return self.headers.get("Host") in {
                "127.0.0.1:" + str(self.server.server_port),
                "localhost:" + str(self.server.server_port),
            }

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--http-port", type=int, default=8768)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--port", default="")
    transport.add_argument("--robot-host", help="Robot hostname or IP address")
    transport.add_argument("--replay", help="Replay JSONL, never opens USB")
    parser.add_argument("--robot-port", type=int, default=8770)
    parser.add_argument("--open-browser", action="store_true")
    parser.add_argument("--tcp-port", type=int, default=8769)
    parser.add_argument("--record-jsonl")
    parser.add_argument("--record-csv")
    parser.add_argument("--parent-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    hub = ClientHub(args.tcp_port)
    bridge = RadarBridge(hub)
    # A launch file may share the token with the ROS dashboard gateway.
    token = os.environ.get("LIDAR_RADAR_TOKEN") or secrets.token_urlsafe(24)
    server = ThreadingHTTPServer(("127.0.0.1", args.http_port),
                                make_handler(bridge, token))
    server.daemon_threads = True
    writer = CaptureWriter(args.record_jsonl, args.record_csv)
    bridge.writer = writer
    url = "http://127.0.0.1:" + str(args.http_port)
    print("LiDAR Radar: " + url, flush=True)
    try:
        if args.replay:
            bridge.replay(args.replay)
        if args.robot_host:
            bridge.connect_robot(args.robot_host, args.robot_port)
        if args.port:
            try:
                bridge.connect(args.port)
            except ValueError as error:
                bridge.error = str(error)
                print(str(error), flush=True)
        if args.open_browser:
            import webbrowser
            webbrowser.open(url)
        if args.parent_stdin:
            def watch_parent():
                # The owning dashboard closes this pipe on shutdown. This only
                # stops the service; stdin is never a motor command channel.
                try:
                    while sys.stdin.buffer.read(1024):
                        pass
                finally:
                    server.shutdown()
            threading.Thread(target=watch_parent, daemon=True).start()
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            bridge.disconnect()
        finally:
            try:
                server.server_close()
            finally:
                try:
                    hub.close()
                finally:
                    writer.close()
    return 3 if _report_capture_outcome(writer) else 0


if __name__ == "__main__":
    raise SystemExit(main())
