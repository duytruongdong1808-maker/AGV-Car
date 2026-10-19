"""Local USB LiDAR bridge. Uses Python stdlib + the installed pyserial."""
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
                       ORC_K2_DIR_GPIO, BOARD_PINS,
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

STOP_MESSAGES = {
    "startup_timeout": "Đã tự dừng: sau 7 giây chưa nhận packet LiDAR hợp lệ. Kiểm tra nguồn motor, nguồn 5 V cảm biến và dây TX → A1/GPIO2.",
    "packet_timeout": "Đã tự dừng: mất packet LiDAR quá 1,5 giây.",
    "target_speed_not_reached": "Đã tự dừng: tốc độ quét chưa đạt ngưỡng sau 10 giây.",
    "overspeed": "Đã tự dừng: ít nhất 3 packet đo mới báo trên 6,5 Hz trong khoảng thời gian tối thiểu 300 ms; kiểm tra tốc độ motor và đường UART 115200 baud.",
    "host_heartbeat_timeout": "Đã tự dừng: mất heartbeat từ máy tính.",
    "pwm_feedback_fault": "Đã tự dừng: phản hồi chân điều khiển M4 không đúng.",
    "hardware_interlock": "Đã dừng theo liên động phần cứng hoặc tác vụ điều khiển.",
    "motor_bus_start_failed": "Không bật M4: Motor Driver V2 chưa xác nhận lệnh I2C. Kiểm tra kết nối driver và nguồn hub.",
    "motor_bus_stop_failed": "Đã hạ PWM M4 về 0 nhưng driver chưa xác nhận STOP qua I2C. Kiểm tra driver trước khi thử lại.",
    "host_stop": "Hub đã xác nhận dừng motor theo lệnh người dùng.",
    "ps4_toggle_off": "Đã dừng LiDAR bằng nút tròn trên PS4.",
    "ps4_disconnected": "Đã tự dừng LiDAR vì tay cầm PS4 mất kết nối.",
}


def motor_status_message(status):
    if (status.get("target_board") == "ORC_K2" and
            status.get("firmware") == ORC_K2_FIRMWARE and
            (type(status.get("firmware_control_revision")) is not int or
             status.get("firmware_control_revision") != ORC_K2_CONTROL_REVISION)):
        return (
            "M4 đang khóa: firmware cần control revision 2 để xác minh phản hồi LiDAR "
            "và thứ tự lệnh. Hãy nạp firmware ORC_K2 mới, kết nối lại và xác nhận "
            "firmware_control_revision=2 trong hello/status."
        )
    if status.get("motor") == "STOP" and status.get("stop_reason") in STOP_MESSAGES:
        return STOP_MESSAGES[status["stop_reason"]]
    if not orc_power_allowed(status):
        return "M4 đang khóa: chưa xác minh nguồn hoặc cấu hình chế độ thử chưa hợp lệ."
    if status.get("motor_bench_override") is True:
        percent = round(status["max_duty"] * 100)
        if status.get("motor_control") == "pid":
            return f"CHẠY THỬ M4 · PID {status.get('target_hz', 5):g} Hz (khuyến nghị 5–6 Hz) · trần {percent}% PWM; nguồn motor chưa xác minh."
        mode = "cố định" if status.get("motor_control") == "fixed_full" else "tối đa"
        return f"CHẠY THỬ M4 · {mode} {percent}% PWM; nguồn motor chưa xác minh."
    return "Đã kết nối ORC_K2. Bấm Bắt đầu quét."


class RadarBridge:
    def __init__(self, hub=None, writer=None):
        self.hub = hub
        self.writer = writer
        self.hello = None
        self.replay_mode = False
        self.last_boot = None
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
        self.message = "Chọn cổng USB rồi kết nối."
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
            raise ValueError("Replay không mở USB hoặc điều khiển motor.")
        if not isinstance(port, str):
            raise ValueError("Cổng USB không hợp lệ.")
        normalized = os.path.normcase(os.path.realpath(port))
        available = {os.path.normcase(os.path.realpath(p.device)) for p in list_ports.comports()}
        if normalized not in available:
            raise ValueError("Không tìm thấy cổng " + port + ".")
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
            raise ValueError("Không mở được " + port +
                             ". Đóng serial monitor bằng Ctrl+C rồi thử lại.") from error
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
            self.ranges = [0] * 360
            self.seen_ms = [0] * 360
            self.last_data_ms = 0
            self.frames = 0
            self.last_scan_quality = None
            self.mode = "none"
            self.error = ""
            self.command_error = ""
            self.stop_reason = ""
            self.message = "Đang kiểm tra bo LiDAR..."
            self.rates.clear()
            self.exit.clear()
            self.touch()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        self._write("stop")
        self._write("hello")
        self._write("status")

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
            raise ValueError("Lệnh không được hỗ trợ.")
        if self.replay_mode:
            raise ValueError("Replay không điều khiển motor.")
        with self.lock:
            now = time.monotonic()
            self._expire_command_locked(now)
            if not self.connected or not self.validated:
                raise ValueError("Kết nối và kiểm tra bo trước khi điều khiển motor.")
            if action == "start":
                if type(expected_generation) is not int:
                    raise ValueError("Lệnh START cần command_generation hiện tại từ /api/state.")
                if expected_generation != self.command_generation:
                    raise ValueError("Trạng thái LiDAR vừa thay đổi. Cập nhật trạng thái rồi thử lại.")
                if not self._status_fresh_locked(now):
                    raise ValueError("Status firmware đã cũ. Chờ status mới trước khi chạy motor.")
                if self.command_pending:
                    raise ValueError("Đang chờ xác nhận lệnh motor trước đó.")
                if self.command_error:
                    raise ValueError("Lệnh trước chưa có trạng thái xác định. Gửi STOP rồi chờ xác nhận trước khi thử START.")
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
                self.message = "Đã gửi START; đang chờ bo xác nhận RUN."
            else:
                self.message = "Đã gửi STOP; đang chờ bo xác nhận STOP."
        try:
            # A STOP that advances the generation while START waits for the
            # serial lock prevents that older START from being written late.
            with self.write_lock:
                with self.lock:
                    if (generation != self.command_generation or
                            self.command_pending != action):
                        raise ValueError("Lệnh đã bị thay thế bởi một lệnh mới hơn; lệnh cũ chưa được gửi.")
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
                        "Không xác định được trạng thái motor sau lỗi gửi lệnh: " + str(error)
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
                f"Chưa nhận xác nhận cho lệnh {action.upper()} sau 3 giây; "
                "trạng thái motor chưa xác định. Kiểm tra status trước khi thử lại."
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
            self.command_error = f"{reason} Trạng thái motor chưa xác định."

    def _confirm_command_status_locked(self, status):
        if (self.command_issued and self.command_expected_motor and
                self.status_counter > self.command_status_baseline and
                status.get("motor") == self.command_expected_motor):
            self.command_pending = None
            self.command_deadline = 0.0
            self.command_issued = False
            self.command_expected_motor = None
            self.command_error = ""
            self.message = "Firmware status đã xác nhận motor " + status["motor"] + "."
            return True
        return False

    def _handle_command_ack(self, obj):
        with self.lock:
            ack_status = dict(obj, type="status")
            try:
                validate_status(ack_status)
            except ProtocolError:
                return
            rx_gpio, pwm_gpio = BOARD_PINS["ORC_K2"]
            if (ack_status.get("target_board") != "ORC_K2" or
                    ack_status.get("firmware") != ORC_K2_FIRMWARE or
                    ack_status.get("rx_gpio") != rx_gpio or
                    ack_status.get("pwm_gpio") != pwm_gpio or
                    ack_status.get("dir_gpio") != ORC_K2_DIR_GPIO or
                    ack_status.get("motor_port") != "M4"):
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
                detail = str(obj.get("stop_reason", "lệnh bị từ chối"))
                self.command_pending = None
                self.command_deadline = 0.0
                self.command_issued = False
                self.command_expected_motor = None
                self.command_error = (
                    f"Hub từ chối lệnh {action.upper()}: {detail}. "
                    "Kiểm tra trạng thái motor trước khi thử lại."
                )
                self.message = self.command_error
            elif obj.get("ok") is True and obj.get("motor") == expected_motor:
                self.command_pending = None
                self.command_deadline = 0.0
                self.command_issued = False
                self.command_expected_motor = None
                self.command_error = ""
                self.message = "Hub đã xác nhận motor " + expected_motor + "."

    def disconnect(self):
        with self.lifecycle_lock:
            self._disconnect()

    def _disconnect(self):
        with self.lock:
            self._invalidate_command_locked("Ngắt kết nối khi đang chờ xác nhận lệnh.")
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
            thread.join(timeout=1.5)
        if device and device.is_open:
            device.close()
        if thread and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=0.5)
            if thread.is_alive():
                with self.lock:
                    self.connected = self.validated = False
                raise ValueError("Reader USB chưa kết thúc; chưa mở kết nối mới.")
        with self.lock:
            self.serial = None
            self.connected = False
            self.validated = False
            self.connecting = False
            self.message = "Đã ngắt USB; đã yêu cầu STOP, chưa có xác nhận sau ngắt kết nối."

    def _accept_scan(self, scan, source):
        scan = validate_scan(scan)
        if source == "live" and scan["target_board"] != "ORC_K2":
            raise ProtocolError("Live scan không khớp profile ORC_K2")
        quality_fields = (
            "packet_count", "missing_packets", "checksum_errors",
            "duplicate_packets", "out_of_order_packets",
            "valid_points", "invalid_points", "missing_points", "coverage", "dropped_scans",
        )
        scan_quality = {field: scan[field] for field in quality_fields}
        with self.lock:
            if self.last_boot == scan["boot_id"]:
                delta = sequence_delta(scan["seq"], self.frame_seq)
                if delta == 0 or delta >= 0x80000000:
                    return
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
        outgoing = dict(scan, capture_source=source, bridge_received_monotonic_ns=time.monotonic_ns())
        if self.hub:
            self.hub.broadcast(outgoing)
        if self.writer:
            self.writer.write_scan(scan, source)

    def replay(self, path):
        frames = load_replay(path)
        with self.lock:
            self._invalidate_command_locked("Replay đã thay đổi nguồn dữ liệu.")
            self.command_error = ""
            self.last_status_at = None
        self.replay_mode = True
        self.connected = self.validated = True
        self.port = "REPLAY"
        self.status = dict(target_board=frames[0]["target_board"], firmware=frames[0]["firmware"],
                           motor="STOP", motor_power_validated=False)
        self.message = "REPLAY: dữ liệu từ bản ghi; không kết nối USB hoặc chạy motor."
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
        heartbeat_at = 0
        stream_requested = False
        timeout_stop_sent = False
        pending = bytearray()
        try:
            while not self.exit.is_set():
                heartbeat.check()
                now = time.monotonic()
                if not self.validated and now - began > 6:
                    raise ValueError("Hub chưa trả hello/status tương thích LDS02RR ORC_K2.")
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
                        self.message = "Đã yêu cầu dừng vì giao diện không còn kết nối."
                elif now - self.last_client <= 4:
                    timeout_stop_sent = False
                raw = device.readline(16385)
                if not raw:
                    continue
                pending.extend(raw)
                if len(pending) > 16384:
                    raise ValueError("USB record vượt giới hạn 16 KiB.")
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
                    rx_gpio, pwm_gpio = BOARD_PINS["ORC_K2"]
                    if (hello["target_board"] != "ORC_K2" or hello["lidar_model"] != "LDS02RR" or
                            hello.get("firmware") != ORC_K2_FIRMWARE or
                            hello["rx_gpio"] != rx_gpio or hello["pwm_gpio"] != pwm_gpio or
                            hello.get("dir_gpio") != ORC_K2_DIR_GPIO or
                            hello.get("motor_port") != "M4"):
                        raise ValueError("Không đúng profile ORC_K2 v7, cổng A0-A1/A1-GPIO2 và M4/PWM14/DIR13.")
                    with self.lock:
                        self.hello = hello
                elif kind == "status":
                    status = validate_status(obj)
                    rx_gpio, pwm_gpio = BOARD_PINS["ORC_K2"]
                    if (status.get("target_board") != "ORC_K2" or
                            status.get("firmware") != ORC_K2_FIRMWARE or
                            status.get("rx_gpio") != rx_gpio or status.get("pwm_gpio") != pwm_gpio or
                            status.get("dir_gpio") != ORC_K2_DIR_GPIO or
                            status.get("motor_port") != "M4"):
                        raise ValueError("Status không khớp profile ORC_K2 v7, A1/GPIO2, M4/PWM14/DIR13.")
                    status_at = time.monotonic()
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
                                    "Đã gửi " + self.command_pending.upper() +
                                    "; đang chờ bo xác nhận " +
                                    self.command_expected_motor + "."
                                )
                            elif self.command_error:
                                self.message = self.command_error
                            else:
                                self.message = motor_status_message(status)
                elif kind == "scan" and self.validated:
                    self._accept_scan(obj, "live")
                elif kind == "ack":
                    self._handle_command_ack(obj)
                if self.validated and not stream_requested:
                    self._write("stream ros")
                    stream_requested = True
        except (OSError, ValueError, ProtocolError, UsbError, serial.SerialException) as error:
            with self.lock:
                self.error = str(error)
                self.message = "Mất kết nối; trạng thái STOP chưa được xác nhận."
        finally:
            heartbeat.stop()
            try:
                self._write("stop")
                self._write("stream off")
            except (OSError, serial.SerialException):
                pass
            if device and device.is_open:
                device.close()
            with self.lock:
                self._invalidate_command_locked(
                    "USB ngắt trước khi bo xác nhận lệnh."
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
                motor_bus_active=self.status.get("motor_bus_active"),
                motor_bus_ok=self.status.get("motor_bus_ok"),
                pwm_ready=self.status.get("pwm_ready"), pwm_fault=self.status.get("pwm_fault"),
                rx_bytes=self.status.get("rx_bytes"),
                measurement_packets=self.status.get("measurement_packets"),
                zero_speed_packets=self.status.get("zero_speed_packets"),
                rx_alt_gpio=self.status.get("rx_alt_gpio"),
                rx_alt_bytes=self.status.get("rx_alt_bytes"),
                rx_gpio_level=self.status.get("rx_gpio_level"),
                rx_alt_gpio_level=self.status.get("rx_alt_gpio_level"),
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
                self.respond(403, {"error": "Host không hợp lệ."})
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
                self.respond(404, {"error": "Không tìm thấy trang."})

        def do_POST(self):
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin", "")
            if (not self.valid_host() or self.headers.get("X-Radar-Token") != token or
                    (origin and origin not in ("http://" + host,))):
                self.respond(403, {"error": "Yêu cầu điều khiển không hợp lệ."})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096:
                    raise ValueError("Nội dung yêu cầu không hợp lệ.")
                obj = json.loads(self.rfile.read(size))
                if not isinstance(obj, dict):
                    raise ValueError("Yêu cầu không hợp lệ.")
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
                    self.respond(404, {"error": "Không hỗ trợ yêu cầu này."})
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
    parser.add_argument("--port", default="")
    parser.add_argument("--open-browser", action="store_true")
    parser.add_argument("--tcp-port", type=int, default=8769)
    parser.add_argument("--replay", help="Replay JSONL, never opens USB")
    parser.add_argument("--record-jsonl")
    parser.add_argument("--record-csv")
    parser.add_argument("--parent-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.replay and args.port:
        parser.error("--replay và --port không dùng cùng nhau")
    hub = ClientHub(args.tcp_port)
    bridge = RadarBridge(hub)
    token = secrets.token_urlsafe(24)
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
