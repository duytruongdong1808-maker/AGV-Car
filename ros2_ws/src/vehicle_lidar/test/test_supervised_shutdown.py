import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize("node_name", ["scan_node", "odom_node"])
def test_mapping_node_exits_when_ros_context_already_stopped(monkeypatch, node_name):
    from importlib import import_module
    rclpy = pytest.importorskip("rclpy")
    module = import_module("vehicle_lidar." + node_name)
    monkeypatch.setattr(rclpy, "spin", lambda node: rclpy.shutdown())
    assert module.main(args=[]) in (0, None)


def test_dashboard_pipe_eof_stops_radar_without_opening_usb():
    module_root = str(Path(__file__).resolve().parents[1])
    env = dict(os.environ, PYTHONPATH=module_root + os.pathsep + os.environ.get("PYTHONPATH", ""))
    process = subprocess.Popen([
        sys.executable, "-m", "vehicle_lidar.radar", "--http-port", "0", "--tcp-port", "0", "--parent-stdin",
    ], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    try:
        output, errors = process.communicate(input=b"", timeout=8)
        assert process.returncode == 0, errors.decode(errors="replace")
        assert b"LiDAR Radar" in output
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=3)
