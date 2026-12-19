import json
import socket
import socketserver
import sys
import threading
import time
import urllib.error
import urllib.request
from queue import Queue, Empty
from types import SimpleNamespace
from concurrent.futures import ThreadPoolExecutor
from http.server import ThreadingHTTPServer

import pytest
from vehicle_lidar.protocol import JsonLineBuffer, ProtocolError, require_fresh_bridge_frame
from vehicle_lidar.radar import RadarBridge, make_handler, motor_status_message
from vehicle_lidar.usb_bridge import ClientHub
from test_orc_profile import identity
from test_reference_host import make_scan


class FragmentedHub:
    """USB protocol fixture; deliberately never touches an OS serial device."""
    def __init__(self, lost_hellos=0, ack_commands=True, apply_commands=True,
                 reject_commands=(), respond_status=True, ack_delay=0.005):
        self.is_open = False
        self.writes = []
        self.incoming = Queue()
        self.lost_hellos = lost_hellos
        self.ack_commands = ack_commands
        self.apply_commands = apply_commands
        self.reject_commands = set(reject_commands)
        self.respond_status = respond_status
        self.ack_delay = ack_delay
        self.motor = "STOP"

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def write(self, data):
        command = data.decode().strip()
        self.writes.append(command)
        if command == "hello" and self.lost_hellos:
            self.lost_hellos -= 1
            return len(data)
        if command in ("start", "stop"):
            rejected = command in self.reject_commands
            if not rejected and self.apply_commands:
                self.motor = "RUN" if command == "start" else "STOP"
            if self.ack_commands:
                _, record = identity()
                record.update(type="ack", command=command, ok=not rejected,
                              motor=self.motor,
                              stop_reason="hardware_interlock" if rejected else "none")
                if self.ack_delay:
                    timer = threading.Timer(self.ack_delay, self.emit, args=(record,))
                    timer.daemon = True
                    timer.start()
                else:
                    self.emit(record)
            return len(data)
        hello, status = identity()
        status["motor"] = self.motor
        record = hello if command == "hello" else status if command == "status" else None
        if record and (command != "status" or self.respond_status):
            self.emit(record)
        return len(data)

    def emit(self, record):
        payload = (json.dumps(record) + "\n").encode()
        for chunk in (payload[:17], payload[17:59], payload[59:]):
            self.incoming.put(chunk)

    def readline(self, _limit):
        try:
            return self.incoming.get(timeout=0.01)
        except Empty:
            return b""


def wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert predicate()


@pytest.fixture
def robot_server():
    servers = []

    def start(motor="STOP", control_source="wifi", drop_first=False, require_running=False,
              silence_first=False):
        class RobotHandler(socketserver.StreamRequestHandler):
            def handle(self):
                commands = []
                self.server.connections.append(commands)
                connection = len(self.server.connections)
                try:
                    while raw := self.rfile.readline():
                        command = raw.decode("ascii").strip()
                        commands.append(command)
                        if silence_first and connection == 1 and "stream ros" in commands[:-1]:
                            continue
                        hello, status = identity()
                        status.update(motor=self.server.motor, control_source=control_source)
                        if command in ("hello", "status"):
                            record = hello if command == "hello" else status
                            self.wfile.write((json.dumps(record) + "\n").encode())
                        elif command == "stream ros":
                            if require_running and self.server.motor != "RUN":
                                continue
                            scan = make_scan()
                            scan.update(target_board="ORC_K2", seq=connection)
                            payload = (json.dumps(scan) + "\n").encode()
                            if drop_first and connection == 1:
                                self.wfile.write(payload[:100])
                                # Let readline return a fragment before EOF.
                                time.sleep(0.15)
                                self.server.dropped.set()
                                return
                            self.wfile.write(payload)
                except (ConnectionError, OSError):
                    pass  # The bridge may close while a reply is being sent.

        server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), RobotHandler)
        server.daemon_threads = True
        server.connections = []
        server.motor = motor
        server.dropped = threading.Event()
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        servers.append((server, thread))
        return server

    yield start
    for server, thread in servers:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_robot_mode_validates_over_tcp_and_reports_wifi_link(robot_server, monkeypatch):
    from vehicle_lidar import radar

    def no_usb_ports():
        pytest.fail("Robot mode must not enumerate USB ports")

    monkeypatch.setattr(radar.list_ports, "comports", no_usb_ports)
    robot = robot_server()
    hub = ClientHub(0)
    client = socket.create_connection(hub.server.getsockname(), timeout=2)
    bridge = RadarBridge(hub)
    try:
        assert bridge.snapshot()["link"] == "none"
        bridge.connect_robot(*robot.server_address)
        wait_for(lambda: bridge.validated)
        assert bridge.snapshot()["link"] == "wifi"
        assert bridge.snapshot()["control_source"] == "wifi"
        wait_for(lambda: bridge.frames == 1)
        parser = JsonLineBuffer()
        messages = []
        while not messages:
            chunk = client.recv(17)
            assert chunk, "Local bridge disconnected before forwarding a scan"
            messages.extend(parser.feed(chunk))
        assert json.loads(messages[0])["capture_source"] == "live"
        assert "stop" not in robot.connections[0]
    finally:
        bridge.disconnect()
        client.close()
        hub.close()
    assert bridge.snapshot()["link"] == "none"


def test_silent_robot_connection_recovers_without_restarting_ps4_lidar(robot_server):
    robot = robot_server(motor="RUN", control_source="ps4", silence_first=True)
    bridge = RadarBridge()
    try:
        bridge.connect_robot(*robot.server_address)
        wait_for(lambda: bridge.frame_seq == 1)
        wait_for(lambda: bridge.frame_seq == 2, timeout=11)
        for commands in robot.connections:
            assert not {"start", "stop", "stream off"}.intersection(commands)
    finally:
        bridge.disconnect()


def test_wifi_backlog_cannot_make_old_scans_fresh_after_micros_wrap(monkeypatch):
    from vehicle_lidar import radar

    frames = []
    bridge = RadarBridge(hub=SimpleNamespace(broadcast=frames.append))
    bridge.robot_address = ("localhost", 8770)
    now = 10_000_000_000
    monkeypatch.setattr(radar.time, "monotonic_ns", lambda: now)

    def send(seq, start_us, boot=42):
        scan = make_scan()
        scan.update(target_board="ORC_K2", boot_id=boot, seq=seq,
                    start_us=start_us, end_us=(start_us + 199000) & 0xFFFFFFFF)
        bridge._accept_scan(scan, "live")

    send(1, 0x100000000 - 300000)
    now += 1_600_000_000
    send(2, 0x100000000 - 100000)
    with pytest.raises(ProtocolError, match="stale"):
        require_fresh_bridge_frame(frames[-1], now, 1.0)
    send(8, 1100000)
    assert require_fresh_bridge_frame(frames[-1], now, 1.0) == pytest.approx(0.2)
    send(9, 1300000)
    assert require_fresh_bridge_frame(frames[-1], now, 1.0) == 0
    now += 3_000_000_000
    send(1, 100000, boot=43)
    assert require_fresh_bridge_frame(frames[-1], now, 1.0) == 0


def test_robot_stream_recovers_after_late_motor_start(robot_server):
    robot = robot_server(control_source="ps4", require_running=True)
    bridge = RadarBridge()
    try:
        bridge.connect_robot(*robot.server_address)
        wait_for(lambda: robot.connections and "stream ros" in robot.connections[0])
        assert bridge.frames == 0
        robot.motor = "RUN"
        wait_for(lambda: bridge.frames == 1, timeout=4)
        assert len(robot.connections) == 1
        assert "start" not in robot.connections[0]
    finally:
        bridge.disconnect()


def test_robot_reconnect_does_not_stop_ps4_owned_run(robot_server):
    robot = robot_server(motor="RUN", control_source="ps4", drop_first=True)
    bridge = RadarBridge()
    try:
        bridge.connect_robot(*robot.server_address)
        wait_for(lambda: len(robot.connections) == 2, timeout=3)
        wait_for(lambda: bridge.validated and bridge.frames == 1)
        for commands in robot.connections:
            assert commands[:2] == ["hello", "status"]
            assert "stop" not in commands
        bridge.last_client = time.monotonic() - 5
        time.sleep(0.2)
        assert "stop" not in robot.connections[1]
    finally:
        bridge.disconnect()


@pytest.mark.parametrize("control_source", ["usb", "wifi", "none"])
def test_robot_reconnect_stops_unowned_run(robot_server, control_source):
    robot = robot_server(motor="RUN", control_source=control_source, drop_first=True)
    bridge = RadarBridge()
    try:
        bridge.connect_robot(*robot.server_address)
        wait_for(lambda: len(robot.connections) == 2, timeout=3)
        wait_for(lambda: "stop" in robot.connections[1])
        for commands in robot.connections:
            assert commands[:2] == ["hello", "status"]
            assert commands.count("stop") == 1
    finally:
        bridge.disconnect()


def test_robot_link_drop_mid_line_reconnects(robot_server):
    robot = robot_server(drop_first=True)
    bridge = RadarBridge()
    try:
        bridge.connect_robot(*robot.server_address)
        assert robot.dropped.wait(2)
        dropped_at = time.monotonic()
        wait_for(lambda: bool(bridge.error))
        assert "127.0.0.1" in bridge.error
        assert not bridge.validated
        wait_for(lambda: len(robot.connections) == 2, timeout=3)
        assert time.monotonic() - dropped_at < 3
        wait_for(lambda: bridge.frames == 1)
        assert robot.connections[1][:2] == ["hello", "status"]
        assert bridge.validated and not bridge.error
        assert bridge.frame_seq == 2
    finally:
        bridge.disconnect()


def test_unresolvable_robot_host_message(monkeypatch):
    def unresolved(*_args, **_kwargs):
        raise socket.gaierror(socket.EAI_NONAME, "Name does not resolve")

    monkeypatch.setattr(socket, "getaddrinfo", unresolved)
    bridge = RadarBridge()
    try:
        bridge.connect_robot("no-such-host.invalid")
        wait_for(lambda: bool(bridge.error))
        assert "no-such-host.invalid" in bridge.error
        assert "IP address" in bridge.error
        assert not bridge.connected and not bridge.validated
    finally:
        bridge.disconnect()


def test_robot_retries_initial_dns_failure_and_recovers(robot_server, monkeypatch):
    robot = robot_server()
    resolve = socket.getaddrinfo
    attempts = []

    def resolve_robot(host, *args, **kwargs):
        if host == "robot-test.invalid":
            attempts.append(time.monotonic())
            if len(attempts) == 1:
                raise socket.gaierror(socket.EAI_NONAME, "Name does not resolve")
            host = "127.0.0.1"
        return resolve(host, *args, **kwargs)

    monkeypatch.setattr(socket, "getaddrinfo", resolve_robot)
    bridge = RadarBridge()
    try:
        bridge.connect_robot("robot-test.invalid", robot.server_address[1])
        wait_for(lambda: bool(bridge.error))
        wait_for(lambda: bridge.validated, timeout=3)
        assert len(attempts) == 2
        assert 1.9 <= attempts[1] - attempts[0] < 3
        assert not bridge.error
    finally:
        bridge.disconnect()


def test_robot_disconnect_cancels_reconnect(robot_server):
    robot = robot_server(drop_first=True)
    bridge = RadarBridge()
    bridge.connect_robot(*robot.server_address)
    assert robot.dropped.wait(2)
    wait_for(lambda: bool(bridge.error))
    bridge.disconnect()
    assert not bridge.thread.is_alive()
    time.sleep(2.1)
    assert len(robot.connections) == 1


@pytest.mark.parametrize("other", [["--port", "COM1"], ["--replay", "scan.jsonl"]])
def test_robot_cli_rejects_other_transports(monkeypatch, capsys, other):
    from vehicle_lidar import radar

    monkeypatch.setattr(sys, "argv", ["radar", "--robot-host", "robot", *other])
    with pytest.raises(SystemExit) as error:
        radar.main()
    assert error.value.code == 2
    assert "not allowed with argument" in capsys.readouterr().err


def test_robot_cli_connects_to_requested_host_and_port(robot_server, monkeypatch):
    from vehicle_lidar import radar

    robot = robot_server()

    def serve_until_streaming(_server, poll_interval):
        wait_for(lambda: robot.connections and "stream ros" in robot.connections[0])

    monkeypatch.setattr(ThreadingHTTPServer, "serve_forever", serve_until_streaming)
    monkeypatch.setattr(sys, "argv", [
        "radar", "--robot-host", "127.0.0.1", "--robot-port", str(robot.server_address[1]),
        "--http-port", "0", "--tcp-port", "0",
    ])
    assert radar.main() == 0
    assert robot.connections[0][:2] == ["hello", "status"]


def test_fragmented_v7_usb_handshake_allows_explicit_pid_5_6hz_bench_start(monkeypatch):
    from vehicle_lidar import radar
    device = FragmentedHub()
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    bridge.last_scan_quality = {"valid_points": 1}
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        assert bridge.snapshot()["link"] == "usb"
        assert bridge.snapshot()["last_scan_quality"] is None
        assert bridge.snapshot()["motor_locked"] is False
        assert bridge.snapshot()["target_hz"] == 5.0
        bridge.command("start", bridge.snapshot()["command_generation"])
        assert "start" in device.writes
        assert "stop" in device.writes
    finally:
        bridge.disconnect()
    assert not device.is_open


def test_discovery_retries_hello_after_priority_stop_flush(monkeypatch):
    from vehicle_lidar import radar
    device = FragmentedHub(lost_hellos=2)
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 4
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        assert device.writes.count("hello") >= 3
        assert "start" not in device.writes
    finally:
        bridge.disconnect()


@pytest.mark.parametrize("revision", [None, 2, 4, True])
def test_control_revision_lock_message_is_actionable_for_old_firmware(revision):
    from vehicle_lidar.radar import motor_status_message

    _, status = identity()
    if revision is None:
        status.pop("firmware_control_revision")
    else:
        status["firmware_control_revision"] = revision
    message = motor_status_message(status)
    assert "control revision 3" in message
    assert "Flash the latest ORC_K2 firmware" in message


@pytest.mark.parametrize(
    ("control_source", "legacy_status", "expected_stop_count"),
    [("ps4", False, 1), ("usb", False, 2), ("wifi", False, 2), ("none", False, 2),
     ("unknown", False, 2), (None, True, 2)],
)
def test_reader_idle_timeout_preserves_ps4_owner_but_stops_usb_or_legacy(
        monkeypatch, control_source, legacy_status, expected_stop_count):
    from vehicle_lidar import radar

    class NoopHeartbeat:
        def __init__(self, _bridge):
            pass

        def start(self):
            pass

        def check(self):
            pass

        def stop(self):
            pass

    class IdleSerial:
        def __init__(self):
            self.is_open = True
            self.writes = []

        def write(self, data):
            self.writes.append(data.decode("ascii").strip())

        def readline(self, _limit):
            bridge.exit.set()
            return b""

        def close(self):
            self.is_open = False

    bridge = RadarBridge()
    hello, status = identity()
    status.update(motor="RUN")
    if not legacy_status:
        status["control_source"] = control_source
    bridge.hello = hello
    bridge.status = status
    bridge.validated = bridge.connected = True
    bridge.last_client = 0
    device = IdleSerial()
    bridge.serial = device
    clock = iter((0, 5))
    monkeypatch.setattr(radar, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    monkeypatch.setattr(radar, "Heartbeat", NoopHeartbeat)

    bridge._reader()

    # _reader always sends the existing final STOP; only USB/legacy gets the
    # additional idle-timeout STOP.
    assert device.writes.count("stop") == expected_stop_count
    assert not device.is_open


@pytest.mark.parametrize("control_source", ["ps4", "usb", "wifi"])
def test_snapshot_forwards_control_source(control_source):
    bridge = RadarBridge()
    bridge.status = {"control_source": control_source}

    assert bridge.snapshot()["control_source"] == control_source


def test_snapshot_defaults_control_source_to_none():
    assert RadarBridge().snapshot()["control_source"] == "none"


def test_explicit_stop_command_remains_global_when_ps4_owns_motor():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.status.update(motor="RUN", control_source="ps4")
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append

    bridge.command("stop")

    assert writes == ["stop", "status"]


def test_start_based_on_pre_stop_generation_is_rejected_without_usb_write():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append
    before_stop = bridge.snapshot()["command_generation"]

    bridge.command("stop")
    with pytest.raises(ValueError, match="has changed"):
        bridge.command("start", before_stop)

    assert writes == ["stop", "status"]
    assert bridge.snapshot()["command_pending"] == "stop"
    assert bridge.snapshot()["command_generation"] > before_stop


def test_stop_supersedes_pending_start_and_remains_the_authoritative_action():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append

    start = bridge.command("start", bridge.snapshot()["command_generation"])
    assert start["command_pending"] == "start"
    assert bridge.snapshot()["command_pending"] == "start"
    stop = bridge.command("stop")

    assert stop["command_generation"] > start["command_generation"]
    assert bridge.snapshot()["command_pending"] == "stop"
    assert writes == ["start", "status", "stop", "status"]


def test_firmware_status_age_blocks_start_but_not_stop(monkeypatch):
    from vehicle_lidar import radar

    clock = [100.0]
    monkeypatch.setattr(radar, "time", SimpleNamespace(
        monotonic=lambda: clock[0], time=time.time))
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = 96.0
    writes = []
    bridge._write = writes.append

    snapshot = bridge.snapshot()
    assert snapshot["status_fresh"] is False
    assert snapshot["status_age_ms"] == 4000
    with pytest.raises(ValueError, match="is stale"):
        bridge.command("start", snapshot["command_generation"])
    bridge.command("stop")
    assert writes == ["stop", "status"]


def test_action_confirmation_requires_write_to_be_issued(monkeypatch):
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append
    with ThreadPoolExecutor(max_workers=1) as pool:
        bridge.write_lock.acquire()
        action = pool.submit(bridge.command, "stop")
        try:
            deadline = time.monotonic() + 1
            while bridge.snapshot()["command_pending"] != "stop" and time.monotonic() < deadline:
                time.sleep(0.001)
            assert bridge.snapshot()["command_pending"] == "stop"
            with bridge.lock:
                bridge.status_counter += 1
                bridge._confirm_command_status_locked(dict(motor="STOP"))
            _, ack = identity()
            ack.update(type="ack", command="stop", ok=True, motor="STOP")
            bridge._handle_command_ack(ack)
            assert bridge.snapshot()["command_pending"] == "stop"
            assert writes == []
        finally:
            bridge.write_lock.release()
        action.result(timeout=2)

    assert writes == ["stop", "status"]
    assert bridge.snapshot()["command_pending"] == "stop"


def test_acknowledged_start_and_stop_are_confirmed_by_firmware_ack(monkeypatch):
    from vehicle_lidar import radar

    device = FragmentedHub(respond_status=True)
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        device.respond_status = False

        bridge.command("start", bridge.snapshot()["command_generation"])
        deadline = time.monotonic() + 1
        while bridge.snapshot()["command_pending"] and time.monotonic() < deadline:
            time.sleep(0.005)
        assert bridge.snapshot()["command_pending"] is None
        assert bridge.snapshot()["command_error"] == ""
        assert bridge.snapshot()["motor"] == "RUN"
        assert "confirmed motor RUN" in bridge.snapshot()["message"]

        bridge.command("stop")
        deadline = time.monotonic() + 1
        while bridge.snapshot()["command_pending"] and time.monotonic() < deadline:
            time.sleep(0.005)
        assert bridge.snapshot()["command_pending"] is None
        assert bridge.snapshot()["motor"] == "STOP"
        assert "confirmed motor STOP" in bridge.snapshot()["message"]
    finally:
        bridge.disconnect()


def test_negative_ack_sets_actionable_error_without_confirming_stop(monkeypatch):
    from vehicle_lidar import radar

    device = FragmentedHub(reject_commands={"start"})
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        bridge.command("start", bridge.snapshot()["command_generation"])
        deadline = time.monotonic() + 1
        while not bridge.snapshot()["command_error"] and time.monotonic() < deadline:
            time.sleep(0.005)
        snapshot = bridge.snapshot()
        assert snapshot["command_pending"] is None
        assert "Hub rejected START" in snapshot["command_error"]
        assert "motor state" in snapshot["command_error"]
    finally:
        bridge.disconnect()


def test_missing_ack_and_nonmatching_status_timeout_to_unknown(monkeypatch):
    from vehicle_lidar import radar

    clock = [100.0]
    monkeypatch.setattr(radar, "time", SimpleNamespace(
        monotonic=lambda: clock[0], time=time.time))
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = clock[0]
    writes = []
    bridge._write = writes.append

    bridge.command("start", bridge.snapshot()["command_generation"])
    assert bridge.snapshot()["command_pending"] == "start"
    clock[0] = 103.01
    snapshot = bridge.snapshot()

    assert snapshot["command_pending"] is None
    assert "is unknown" in snapshot["command_error"]
    assert snapshot["motor"] == "STOP"
    assert writes == ["start", "status"]


def test_disconnect_and_reconnect_invalidate_pending_generation(monkeypatch):
    from vehicle_lidar import radar

    device = FragmentedHub(ack_commands=False, apply_commands=False)
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        initial = bridge.snapshot()
        bridge.command("start", initial["command_generation"])
        assert bridge.snapshot()["command_pending"] == "start"

        bridge.disconnect()
        disconnected = bridge.snapshot()
        assert disconnected["command_pending"] is None
        assert disconnected["command_generation"] > initial["command_generation"]
        assert disconnected["status_fresh"] is False
        assert "waiting for command confirmation" in disconnected["command_error"]

        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        reconnected = bridge.snapshot()
        assert reconnected["command_generation"] > disconnected["command_generation"]
        assert reconnected["status_fresh"] is True
        with pytest.raises(ValueError, match="has changed"):
            bridge.command("start", initial["command_generation"])
        assert device.writes.count("start") == 1
    finally:
        bridge.disconnect()


@pytest.mark.parametrize("reason", ["ps4_toggle_off", "ps4_disconnected"])
def test_ps4_stop_reasons_have_specific_status_messages(reason):
    assert "PS4" in motor_status_message(dict(motor="STOP", stop_reason=reason))


def test_overspeed_stop_has_uart_diagnostic_message():
    message = motor_status_message(dict(motor="STOP", stop_reason="overspeed"))
    assert "3 fresh measurement packets" in message
    assert "300 ms" in message
    assert "6.5 Hz" in message
    assert "115200 baud UART" in message


def test_discovery_discards_malformed_usb_tail_before_validating(monkeypatch):
    from vehicle_lidar import radar
    device = FragmentedHub(lost_hellos=2)
    device.incoming.put(b'{"type":"ack","target_board":"ORC_K2"garbled\n')
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        assert not bridge.validated
        with pytest.raises(ValueError, match="Connect"):
            bridge.command("start")
        deadline = time.monotonic() + 4
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        assert device.writes.count("hello") >= 3
        assert "start" not in device.writes
    finally:
        bridge.disconnect()


@pytest.mark.parametrize("payload", [b'{"bad":invalid}\n', b"legacy telemetry\n"])
def test_discovery_deadline_applies_even_when_usb_never_goes_idle(monkeypatch, payload):
    from vehicle_lidar import radar
    clock = iter(i / 4 for i in range(100))
    monkeypatch.setattr(radar, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    bridge = RadarBridge()
    device = FragmentedHub()
    device.open()
    device.readline = lambda _limit: payload
    bridge.serial = device
    bridge.connected = bridge.connecting = True
    bridge._reader()
    assert not bridge.connected and not bridge.validated
    assert "hello/status" in bridge.error
    assert "start" not in device.writes
    assert not device.is_open


def test_malformed_json_after_validation_still_disconnects(monkeypatch):
    from vehicle_lidar import radar
    device = FragmentedHub()
    monkeypatch.setattr(radar.serial, "Serial", lambda: device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device="fixture-only", description="fixture", hwid="303A:1001")])
    bridge = RadarBridge()
    try:
        bridge.connect("fixture-only")
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        device.incoming.put(b'{"type":"status"corrupt}\n')
        deadline = time.monotonic() + 2
        while bridge.connected and time.monotonic() < deadline:
            time.sleep(0.01)
        assert not bridge.connected and not bridge.validated
        assert bridge.error
        assert "start" not in device.writes
    finally:
        bridge.disconnect()


@pytest.mark.parametrize("wrong_profile", [True, False])
def test_discovery_rejects_valid_json_with_wrong_profile_or_schema(wrong_profile):
    bridge = RadarBridge()
    device = FragmentedHub()
    device.open()
    hello, _ = identity()
    if wrong_profile:
        hello["target_board"] = "S3_N16R8"
    else:
        del hello["uart_baud"]
    device.incoming.put((json.dumps(hello) + "\n").encode())
    bridge.serial = device
    bridge.connected = bridge.connecting = True
    bridge._reader()
    assert not bridge.connected and not bridge.validated
    assert bridge.error
    if wrong_profile:
        assert "ORC_K2 v8" in bridge.error
    assert "start" not in device.writes
    assert not device.is_open


@pytest.mark.parametrize("bad_record", ["hello", "status"])
@pytest.mark.parametrize(
    ("firmware", "rx_gpio", "pwm_gpio", "dir_gpio", "motor_control"),
    [("orc-lds02rr-1", 1, 8, 7, "pid"), ("orc-lds02rr-2", 1, 8, 7, "pid"),
     ("orc-lds02rr-3", 1, 14, 13, "pid"),
     ("orc-lds02rr-4", 2, 14, 13, "fixed_full"),
     ("orc-lds02rr-5", 2, 14, 13, "pid"),
     ("orc-lds02rr-6", 2, 14, 13, "fixed_full"),
     ("orc-lds02rr-7", 2, 14, 13, "pid")],
)
def test_discovery_rejects_old_orc_profiles_without_motor_command(
        bad_record, firmware, rx_gpio, pwm_gpio, dir_gpio, motor_control):
    bridge = RadarBridge()
    device = FragmentedHub()
    device.open()
    hello, status = identity()
    old_record = hello if bad_record == "hello" else status
    old_record.update(firmware=firmware, rx_gpio=rx_gpio,
                      pwm_gpio=pwm_gpio, dir_gpio=dir_gpio, motor_control=motor_control)
    device.incoming.put((json.dumps(hello) + "\n").encode())
    device.incoming.put((json.dumps(status) + "\n").encode())
    bridge.serial = device
    bridge.connected = bridge.connecting = True

    bridge._reader()

    assert not bridge.connected and not bridge.validated
    assert bridge.error
    assert "ORC_K2 v8" in bridge.error
    assert "start" not in device.writes
    assert not device.is_open


def test_overlapping_connections_leave_only_one_device_and_reader(monkeypatch):
    from vehicle_lidar import radar
    devices = []
    def make_device():
        device = FragmentedHub()
        devices.append(device)
        return device
    monkeypatch.setattr(radar.serial, "Serial", make_device)
    monkeypatch.setattr(radar.list_ports, "comports", lambda: [
        SimpleNamespace(device=p, description="fixture", hwid="303A:1001")
        for p in ("fixture-a", "fixture-b")])
    bridge = RadarBridge()
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            jobs = [pool.submit(bridge.connect, port) for port in ("fixture-a", "fixture-b")]
            for job in jobs:
                job.result(timeout=4)
        deadline = time.monotonic() + 2
        while not bridge.validated and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bridge.validated, bridge.error
        assert len(devices) == 2
        assert sum(device.is_open for device in devices) == 1
        assert bridge.serial is devices[-1]
        assert bridge.thread.is_alive()
        assert all("start" not in device.writes for device in devices)
    finally:
        bridge.disconnect()
    assert all(not device.is_open for device in devices)


def test_radar_refuses_locked_start_without_writing_to_usb():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.status["target_hz"] = 4.0  # Bench override targets must be within 5–6 Hz.
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append
    with pytest.raises(ValueError, match="locked"):
        bridge.command("start", bridge.snapshot()["command_generation"])
    assert writes == []
    bridge.command("stop")
    assert writes == ["stop", "status"]
    assert bridge.snapshot()["motor_locked"] is True


def test_resource_snapshot_preserves_unknowns_and_isolates_mutable_metrics():
    bridge = RadarBridge()
    assert bridge.snapshot()["resources"] is None
    bridge.status = dict(
        firmware_control_revision=3, source_revision="abc123", source_dirty=False,
        source_dirty_known=True, build_environment="s3_serial", source_fingerprint="sha256:test",
        resources=dict(runtime=dict(stack_min_free_bytes=dict(orc_control=None, orc_usb_io=0))),
    )
    snapshot = bridge.snapshot()
    assert snapshot["firmware_control_revision"] == 3
    assert snapshot["source_dirty"] is False and snapshot["source_dirty_known"] is True
    assert snapshot["resources"]["runtime"]["stack_min_free_bytes"] == dict(
        orc_control=None, orc_usb_io=0)
    snapshot["resources"]["runtime"]["stack_min_free_bytes"]["orc_usb_io"] = 99
    assert bridge.status["resources"]["runtime"]["stack_min_free_bytes"]["orc_usb_io"] == 0


def test_driver_diagnostics_do_not_claim_motor_voltage_or_rotation():
    bridge = RadarBridge()
    assert bridge.snapshot()["motor_driver"] is None
    bridge.status = dict(motor_port="D5", motor_driver="TB6612FNG",
                         motor="RUN", scan_hz=0, rx_bytes=0, ros_dropped=7)
    snapshot = bridge.snapshot()
    assert snapshot["motor_port"] == "D5"
    assert snapshot["motor_driver"] == "TB6612FNG"
    assert snapshot["ros_dropped"] == 7
    assert snapshot["scan_hz"] == 0 and snapshot["rx_bytes"] == 0
    # The external TB6612 has no I2C bus step, so no bus fault is reported.
    assert "motor_bus_ok" not in snapshot
    assert "D6/GPIO9" in motor_status_message(dict(motor="STOP", stop_reason="startup_timeout"))
    assert "D5/GPIO8" in motor_status_message(dict(motor="STOP", stop_reason="pwm_feedback_fault"))


def test_rx_diagnostics_do_not_become_scan_data():
    bridge = RadarBridge()
    bridge.status = dict(rx_bytes=0, rx_gpio_level=1,
                         packet_usable_readings=12, packet_invalid_data_readings=2,
                         packet_strength_warnings=1, packet_zero_distances=3,
                         zero_speed_packets=4,
                         index_transitions=8, index_invalid=0, index_duplicates=0,
                         index_backwards=0)
    snapshot = bridge.snapshot()
    assert snapshot["rx_gpio_level"] == 1 and "rx_alt_bytes" not in snapshot
    assert snapshot["rx_bytes"] == 0 and snapshot["frames"] == 0
    assert snapshot["last_scan_quality"] is None
    assert snapshot["points"] == []
    assert snapshot["packet_usable_readings"] == 12
    assert snapshot["packet_invalid_data_readings"] == 2
    assert snapshot["packet_strength_warnings"] == 1
    assert snapshot["packet_zero_distances"] == 3
    assert snapshot["zero_speed_packets"] == 4
    assert snapshot["index_transitions"] == snapshot["index_valid_transitions"] == 8


def test_measurement_packet_counter_is_forwarded_only_when_firmware_provides_it():
    bridge = RadarBridge()
    assert bridge.snapshot()["measurement_packets"] is None
    bridge.status["measurement_packets"] = 27
    assert bridge.snapshot()["measurement_packets"] == 27


def test_radar_bench_start_requires_explicit_action_and_preserves_warning():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append
    assert bridge.snapshot()["motor_locked"] is False
    assert bridge.snapshot()["motor_bench_override"] is True
    assert bridge.snapshot()["target_hz"] == 5.0
    assert writes == []
    bridge.command("start", bridge.snapshot()["command_generation"])
    assert writes == ["start", "status"]


def test_pid_snapshot_exposes_target_and_retained_diagnostics():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.status.update(duty_raw=0, pwm_hz=0, rx_bytes=0,
                         last_run_duty_raw=2048, last_run_pwm_hz=0,
                         stop_reason="startup_timeout")
    bridge.connected = bridge.validated = True
    snapshot = bridge.snapshot()
    assert snapshot["motor_control"] == "pid"
    assert snapshot["max_duty"] == 1
    assert snapshot["target_hz"] == 5.0
    assert snapshot["duty_raw"] == 0
    assert snapshot["last_run_duty_raw"] == 2048
    assert "7 seconds" in motor_status_message(bridge.status)
    message = motor_status_message(dict(bridge.status, motor="RUN", stop_reason="none"))
    assert "PID 5 Hz" in message
    assert "recommended 5–6 Hz" in message
    assert "ceiling 100%" in message


def test_last_scan_packet_completeness_is_separate_from_distance_returns():
    bridge = RadarBridge()
    complete_no_returns = make_scan(valid_points=0, invalid_points=360)
    complete_no_returns["target_board"] = "ORC_K2"
    bridge._accept_scan(complete_no_returns, "live")
    quality = bridge.snapshot()["last_scan_quality"]
    assert quality["packet_count"] == 90 and quality["missing_packets"] == 0
    assert quality["checksum_errors"] == quality["duplicate_packets"] == 0
    assert quality["valid_points"] == 0 and quality["invalid_points"] == 360
    assert bridge.snapshot()["last_scan_packets_complete"] is True

    missing_packet_scan = make_scan(valid_points=356, missing_packets=1)
    missing_packet_scan.update(target_board="ORC_K2", seq=6)
    bridge._accept_scan(missing_packet_scan, "live")
    quality = bridge.snapshot()["last_scan_quality"]
    assert quality["packet_count"] == 89 and quality["missing_packets"] == 1
    assert quality["valid_points"] == 356 and quality["missing_points"] == 4
    assert bridge.snapshot()["last_scan_packets_complete"] is False

    checksum_error_scan = make_scan()
    checksum_error_scan.update(target_board="ORC_K2", seq=7, checksum_errors=1)
    bridge._accept_scan(checksum_error_scan, "live")
    assert bridge.snapshot()["last_scan_packets_complete"] is False


def test_replay_dashboard_and_ros_share_same_fanout_without_usb(tmp_path):
    scan = make_scan(valid_points=359, invalid_points=1)
    path = tmp_path / "replay.jsonl"
    path.write_text(json.dumps(dict(capture_source="synthetic", frame=scan)) + "\n")
    hub = ClientHub(0)
    port = hub.server.getsockname()[1]
    bridge = RadarBridge(hub)
    client = socket.create_connection(("127.0.0.1", port), timeout=2)
    client.settimeout(2)
    try:
        bridge.replay(str(path))
        parser = JsonLineBuffer()
        messages = []
        while len(messages) < 3:
            messages.extend(json.loads(line) for line in parser.feed(client.recv(8192)))
        assert [m["seq"] for m in messages[:3]] == sorted({m["seq"] for m in messages[:3]})
        assert all(m["capture_source"] == "replay" for m in messages)
        assert all(len(m["ranges_mm"]) == 360 for m in messages)
        snapshot = bridge.snapshot()
        assert snapshot["capture_source"] == "replay"
        assert snapshot["link"] == "replay"
        assert snapshot["motor_locked"] and snapshot["frames"] >= 3
        assert len(snapshot["points"]) == 359
        assert snapshot["last_scan_quality"] == {
            "packet_count": 90, "missing_packets": 0, "checksum_errors": 0,
            "duplicate_packets": 0,
            "out_of_order_packets": 0, "valid_points": 359, "invalid_points": 1,
            "missing_points": 0, "coverage": 359 / 360, "dropped_scans": 0,
        }
        with pytest.raises(ValueError, match="Replay"):
            bridge.command("start")
        assert bridge.serial is None
    finally:
        bridge.disconnect()
        client.close()
        hub.close()


def test_http_token_and_same_origin_are_required_for_control():
    bridge = RadarBridge()
    bridge.hello, bridge.status = identity()
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    writes = []
    bridge._write = writes.append
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(bridge, "test-token"))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = "http://127.0.0.1:" + str(server.server_port)
    try:
        with urllib.request.urlopen(url) as response:
            html = response.read().decode()
            assert "test-token" in html and "motor_locked" in html
            assert "LiDAR Radar · ORC D5/D6" in html
            assert "ORC K2 · PWM D5 · RX D6 · TB6612" in html
            assert "M4/A1" not in html
            assert "ORC M4/A0" not in html
            assert "Start scan · fixed 100%" in html
            assert "Packets passing checksum" in html
            assert "Checksum-valid packets" not in html
            assert "Packets with valid index" in html
            assert "All 90 packets received" in html and "Missing/bad packets" in html
            assert "points with distance" in html and "last_scan_packets_complete" in html
            assert "packet_usable_readings" in html and "Firmware parser/index counters" in html
            assert "last_scan_quality" in html and "No valid scan frame yet" in html
            assert "./radarApi.js" in html
        with urllib.request.urlopen(url + "/radarApi.js") as response:
            assert response.headers.get_content_type() == "application/javascript"
            assert "createRadarApi" in response.read().decode()
        with urllib.request.urlopen(url + "/api/health") as response:
            health = json.loads(response.read())
            assert health["embed_protocol"] == "lds02rr-radar.v1"
            assert health["control_protocol"] == "lds02rr-radar-control.v2"
        request = urllib.request.Request(url + "/api/command", data=b'{"action":"start"}')
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        assert error.value.code == 403
        request.add_header("X-Radar-Token", "test-token")
        request.add_header("Origin", "https://untrusted.example")
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        assert error.value.code == 403
        request = urllib.request.Request(url + "/api/state", headers={"Host": "untrusted.example"})
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        assert error.value.code == 403

        missing_generation = urllib.request.Request(
            url + "/api/command", data=b'{"action":"start"}',
            headers={"X-Radar-Token": "test-token", "Origin": url},
        )
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(missing_generation)
        assert error.value.code == 400
        assert "command_generation" in json.loads(error.value.read())['error']

        expected_generation = bridge.snapshot()["command_generation"]
        command_request = urllib.request.Request(
            url + "/api/command",
            data=json.dumps({"action": "start",
                             "expected_generation": expected_generation}).encode(),
            headers={"Content-Type": "application/json",
                     "X-Radar-Token": "test-token", "Origin": url},
        )
        with urllib.request.urlopen(command_request) as response:
            result = json.loads(response.read())
        assert result["ok"] is True
        assert result["command_pending"] == "start"
        assert result["command_generation"] > expected_generation
        assert writes == ["start", "status"]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
