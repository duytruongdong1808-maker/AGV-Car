import csv
import datetime as dt
import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from vehicle_lidar import usb_bridge
from vehicle_lidar.radar import RadarBridge
from vehicle_lidar.usb_bridge import CaptureWriter, load_replay, prepare_replay_frame
from test_reference_host import make_scan
from test_orc_profile import identity


class MemorySink:
    def __init__(self, *, block_first_write=False, write_error=None):
        self.block_first_write = block_first_write
        self.write_error = write_error
        self.write_entered = threading.Event()
        self.release_write = threading.Event()
        self.closed = threading.Event()
        self.close_count = 0
        self.content = ""
        self._lock = threading.Lock()
        if not block_first_write:
            self.release_write.set()

    def write(self, value):
        first_write = not self.write_entered.is_set()
        self.write_entered.set()
        if first_write and self.block_first_write:
            self.release_write.wait(2.0)
        if self.write_error is not None:
            raise self.write_error
        with self._lock:
            self.content += value
        return len(value)

    def flush(self):
        pass

    def close(self):
        self.close_count += 1
        self.closed.set()


class RecordingHub:
    def __init__(self):
        self.frames = []

    def broadcast(self, frame):
        self.frames.append(frame)


def install_fake_open(monkeypatch, path, sink):
    original_open = Path.open

    def fake_open(candidate, *args, **kwargs):
        if candidate == path:
            return sink
        return original_open(candidate, *args, **kwargs)

    monkeypatch.setattr(Path, "open", fake_open)


def enqueue_from_thread(writer, scan, source="live"):
    done = threading.Event()
    thread = threading.Thread(
        target=lambda: (writer.write_scan(scan, source), done.set()), daemon=True
    )
    thread.start()
    assert done.wait(0.5), "write_scan waited for the capture sink"
    thread.join(timeout=0.5)


def test_write_scan_is_nonblocking_and_bounded_queue_drops_oldest(tmp_path, monkeypatch):
    path = tmp_path / "blocked.jsonl"
    sink = MemorySink(block_first_write=True)
    install_fake_open(monkeypatch, path, sink)
    writer = CaptureWriter(str(path), None, queue_frames=2)
    try:
        first = make_scan()
        first["seq"] = 1
        enqueue_from_thread(writer, first)
        assert sink.write_entered.wait(0.5)

        for sequence in (2, 3, 4):
            scan = make_scan()
            scan["seq"] = sequence
            enqueue_from_thread(writer, scan)

        assert writer.diagnostics["pending"] == 3
        assert writer.diagnostics["dropped_scans"] == 1
    finally:
        sink.release_write.set()
        writer.close()

    records = [json.loads(line) for line in sink.content.splitlines()]
    assert [record["frame"]["seq"] for record in records] == [1, 3, 4]
    assert writer.diagnostics["pending"] == 0
    assert writer.diagnostics["dropped_scans"] == 1


@pytest.mark.parametrize(
    ("option", "value"),
    [
        ("queue_frames", 0),
        ("queue_frames", True),
        ("queue_frames", math.nan),
        ("queue_frames", math.inf),
        ("close_timeout_s", -1),
        ("close_timeout_s", True),
        ("close_timeout_s", math.nan),
        ("close_timeout_s", math.inf),
    ],
)
def test_invalid_capture_limits_are_rejected_before_starting_worker(
        monkeypatch, option, value):
    def forbidden_thread(*_args, **_kwargs):
        pytest.fail("invalid capture limits must be rejected before starting a thread")

    monkeypatch.setattr(usb_bridge.threading, "Thread", forbidden_thread)
    with pytest.raises(ValueError):
        CaptureWriter("capture.jsonl", None, **{option: value})


def test_capture_without_paths_does_not_start_a_worker(monkeypatch):
    def forbidden_thread(*_args, **_kwargs):
        pytest.fail("capture without paths must not start a thread")

    monkeypatch.setattr(usb_bridge.threading, "Thread", forbidden_thread)
    writer = CaptureWriter(None, None)
    writer.write_scan(make_scan(), "live")
    writer.close()
    assert writer.diagnostics == {
        "enabled": False,
        "dropped_scans": 0,
        "error": None,
        "pending": 0,
        "timed_out": False,
    }


def test_enqueue_copies_frame_and_stamps_enqueue_time_while_open_is_blocked(
        tmp_path, monkeypatch):
    path = tmp_path / "delayed-open.jsonl"
    opened = threading.Event()
    release_open = threading.Event()
    sink = MemorySink()
    original_open = Path.open

    def delayed_open(candidate, *args, **kwargs):
        if candidate == path:
            opened.set()
            release_open.wait(2.0)
            return sink
        return original_open(candidate, *args, **kwargs)

    monkeypatch.setattr(Path, "open", delayed_open)
    writer = CaptureWriter(str(path), None)
    try:
        assert opened.wait(0.5)
        expected_utc = dt.datetime(2026, 10, 19, 1, 2, 3, 456000,
                                   tzinfo=dt.timezone.utc)

        class FixedDateTime:
            @staticmethod
            def now(_timezone):
                return expected_utc

        monkeypatch.setattr(usb_bridge.dt, "datetime", FixedDateTime)
        monkeypatch.setattr(usb_bridge.time, "monotonic_ns", lambda: 123456789)
        scan = make_scan()
        scan["seq"] = 5
        writer.write_scan(scan, "replay")
        scan["seq"] = 99
        scan["ranges_mm"][0] = 321
        scan["quality"][0] = 7
    finally:
        release_open.set()
        writer.close()

    record = json.loads(sink.content)
    assert record["capture_source"] == "replay"
    assert record["received_utc"] == expected_utc.isoformat(timespec="milliseconds")
    assert record["received_monotonic_ns"] == 123456789
    assert record["frame"]["seq"] == 5
    assert record["frame"]["ranges_mm"][0] == 1000
    assert record["frame"]["quality"][0] == 100


def test_jsonl_csv_schema_and_replay_compatibility(tmp_path):
    jsonl_path = tmp_path / "capture.jsonl"
    csv_path = tmp_path / "capture.csv"
    writer = CaptureWriter(str(jsonl_path), str(csv_path))
    first = make_scan()
    first.update(target_board="ORC_K2", seq=11)
    second = make_scan(valid_points=359, invalid_points=1)
    second.update(target_board="ORC_K2", seq=12)
    writer.write_scan(first, "live")
    writer.write_scan(second, "replay")
    writer.close()

    records = [json.loads(line) for line in jsonl_path.read_text(encoding="utf-8").splitlines()]
    assert [record["capture_source"] for record in records] == ["live", "replay"]
    assert [record["frame"]["seq"] for record in records] == [11, 12]
    assert all("received_utc" in record and "received_monotonic_ns" in record
               for record in records)
    replay_frames = load_replay(str(jsonl_path))
    replay = prepare_replay_frame(replay_frames[1], 123, 7, 1, 456)
    assert replay["recorded_seq"] == 12
    assert replay["capture_source"] == "replay"
    assert replay["bridge_received_monotonic_ns"] == 456

    with csv_path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        assert reader.fieldnames == CaptureWriter.CSV_HEADER
    assert len(rows) == 720
    assert rows[0]["capture_source"] == "live"
    assert rows[0]["received_utc"] == records[0]["received_utc"]
    assert rows[0]["angle_deg"] == "0"
    assert rows[359]["angle_deg"] == "359"
    assert rows[360]["capture_source"] == "replay"
    assert rows[360]["seq"] == "12"


def test_radar_bridge_keeps_accepting_scans_when_capture_write_fails(tmp_path, monkeypatch):
    path = tmp_path / "error.jsonl"
    sink = MemorySink(write_error=OSError("simulated disk error"))
    install_fake_open(monkeypatch, path, sink)
    writer = CaptureWriter(str(path), None)
    hub = RecordingHub()
    bridge = RadarBridge(hub, writer)
    scan = make_scan()
    scan.update(target_board="ORC_K2", seq=18)

    bridge._accept_scan(scan, "live")
    assert len(hub.frames) == 1
    writer.close()

    diagnostic = writer.diagnostics
    assert sink.write_entered.is_set()
    assert "simulated disk error" in diagnostic["error"]
    assert diagnostic["pending"] == 0
    snapshot = bridge.snapshot()
    assert snapshot["capture_dropped_scans"] == 0
    assert "simulated disk error" in snapshot["capture_error"]
    assert snapshot["capture_pending"] == 0

    hello, status = identity()
    bridge.hello, bridge.status = hello, status
    bridge.connected = bridge.validated = True
    bridge.last_status_at = time.monotonic()
    commands = []
    bridge._write = commands.append
    bridge.command("start", bridge.snapshot()["command_generation"])
    assert commands == ["start", "status"]


def test_capture_open_failure_is_async_and_visible_in_radar_state(tmp_path, monkeypatch):
    path = tmp_path / "missing.jsonl"
    original_open = Path.open

    def failing_open(candidate, *args, **kwargs):
        if candidate == path:
            raise OSError("simulated open error")
        return original_open(candidate, *args, **kwargs)

    monkeypatch.setattr(Path, "open", failing_open)
    writer = CaptureWriter(str(path), None)
    hub = RecordingHub()
    bridge = RadarBridge(hub, writer)
    scan = make_scan()
    scan.update(target_board="ORC_K2", seq=19)

    bridge._accept_scan(scan, "live")
    assert len(hub.frames) == 1
    writer.close()

    snapshot = bridge.snapshot()
    assert "simulated open error" in snapshot["capture_error"]
    assert snapshot["capture_pending"] == 0


def test_stream_reports_capture_failure_and_still_runs_stop_cleanup(
        tmp_path, monkeypatch, capsys):
    path = tmp_path / "cli-error.jsonl"
    sink = MemorySink(write_error=OSError("simulated CLI disk error"))
    install_fake_open(monkeypatch, path, sink)
    cleanup = []

    class FakePort:
        def __enter__(self):
            return object()

        def __exit__(self, *_args):
            cleanup.append("port")

    class FakeLink:
        def __init__(self, _port):
            self.reads = 0

        def read_message(self, _timeout):
            self.reads += 1
            if self.reads == 1:
                scan = make_scan()
                scan.update(target_board="ORC_K2", seq=21)
                return scan
            raise KeyboardInterrupt

    class FakeHeartbeat:
        def __init__(self, _link):
            pass

        def start(self):
            pass

        def check(self):
            pass

        def stop(self):
            cleanup.append("heartbeat")

    hello, status = identity()
    monkeypatch.setattr(usb_bridge, "open_port", lambda _args: FakePort())
    monkeypatch.setattr(usb_bridge, "JsonLink", FakeLink)
    monkeypatch.setattr(usb_bridge, "Heartbeat", FakeHeartbeat)
    monkeypatch.setattr(usb_bridge, "_prepare_live", lambda *_args: (hello, status))
    monkeypatch.setattr(
        usb_bridge, "_stop_and_disable_stream", lambda _link: cleanup.append("stop")
    )
    args = SimpleNamespace(
        record_jsonl=str(path),
        record_csv=None,
        start=False,
        expected_board="ORC_K2",
        seconds=10.0,
        all_angles=False,
        angles=[0],
        max_print_hz=1.0,
    )

    result = usb_bridge.run_stream(args)

    captured = capsys.readouterr()
    assert result == 3
    assert "Capture incomplete" in captured.err
    assert "simulated CLI disk error" in captured.err
    assert cleanup == ["heartbeat", "stop", "port"]


def test_close_timeout_is_bounded_and_worker_closes_sink_after_unblock(tmp_path, monkeypatch):
    path = tmp_path / "stalled.jsonl"
    sink = MemorySink(block_first_write=True)
    install_fake_open(monkeypatch, path, sink)
    writer = CaptureWriter(str(path), None, close_timeout_s=0.02)
    writer.write_scan(make_scan(), "live")
    assert sink.write_entered.wait(0.5)
    writer.write_scan(make_scan(), "live")

    start = time.monotonic()
    writer.close()
    assert time.monotonic() - start < 0.5
    assert writer.diagnostics["timed_out"] is True
    assert "timed out" in writer.diagnostics["error"]
    assert writer.diagnostics["pending"] == 2
    assert sink.close_count == 0

    sink.release_write.set()
    writer._thread.join(timeout=1.0)
    assert not writer._thread.is_alive()
    assert sink.closed.is_set()
    assert sink.close_count == 1
    assert writer.diagnostics["pending"] == 0
    writer.close()
    assert sink.close_count == 1
