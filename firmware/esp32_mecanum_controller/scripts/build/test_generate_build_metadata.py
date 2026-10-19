from __future__ import annotations

import sys
from pathlib import Path

import pytest


SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import generate_build_metadata as metadata  # noqa: E402


def _input_tree(root: Path) -> None:
    files = {
        "firmware/esp32_mecanum_controller/platformio.ini": "[env:s3_serial]\n",
        "firmware/esp32_mecanum_controller/src/main.cpp": "int control = 1;\n",
        "firmware/esp32_mecanum_controller/include/hardware_map.h": "#define PIN 2\n",
        "firmware/esp32_mecanum_controller/scripts/build/generate_robot_config.py": "robot generator input\n",
        "firmware/esp32_mecanum_controller/scripts/build/generate_build_metadata.py": "generator input\n",
        "config/robot/robot_params_real.yaml": "wheel_radius: 0.02\n",
        "config/robot/robot_params.yaml": "wheel_radius: 0.02\n",
    }
    for relative, content in files.items():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")


def test_fingerprint_is_stable_for_identical_inputs(tmp_path):
    _input_tree(tmp_path)
    first = metadata.source_fingerprint(tmp_path, "s3_serial")
    second = metadata.source_fingerprint(tmp_path, "s3_serial")
    assert first == second
    assert first.startswith("sha256:")
    assert len(first.removeprefix("sha256:")) == 64


def test_fingerprint_changes_for_firmware_source_and_robot_config(tmp_path):
    _input_tree(tmp_path)
    original = metadata.source_fingerprint(tmp_path, "s3_serial")

    source = tmp_path / "firmware/esp32_mecanum_controller/src/main.cpp"
    source.write_text("int control = 2;\n", encoding="utf-8")
    source_changed = metadata.source_fingerprint(tmp_path, "s3_serial")
    assert source_changed != original

    config = tmp_path / "config/robot/robot_params_real.yaml"
    config.write_text("wheel_radius: 0.021\n", encoding="utf-8")
    assert metadata.source_fingerprint(tmp_path, "s3_serial") != source_changed


@pytest.mark.parametrize("relative", [
    "firmware/esp32_mecanum_controller/scripts/build/generate_robot_config.py",
    "firmware/esp32_mecanum_controller/scripts/build/generate_build_metadata.py",
])
def test_fingerprint_includes_production_build_generators(tmp_path, relative):
    _input_tree(tmp_path)
    original = metadata.source_fingerprint(tmp_path, "s3_serial")
    generator = tmp_path / relative
    generator.write_text(generator.read_text(encoding="utf-8") + "changed\n", encoding="utf-8")
    assert metadata.source_fingerprint(tmp_path, "s3_serial") != original


def test_fingerprint_excludes_secrets_docs_tests_and_build_outputs(tmp_path):
    _input_tree(tmp_path)
    original = metadata.source_fingerprint(tmp_path, "s3_serial")
    excluded = {
        "firmware/esp32_mecanum_controller/include/wifi_secrets.h": "ssid: private\n",
        "firmware/esp32_mecanum_controller/include/wifi_secrets.example.h": "template\n",
        "firmware/esp32_mecanum_controller/include/credentials.json": "{\"password\":\"x\"}\n",
        "firmware/esp32_mecanum_controller/docs/build-notes.md": "editorial update\n",
        "firmware/esp32_mecanum_controller/test/test_fake.cpp": "test update\n",
        "firmware/esp32_mecanum_controller/.pio/build/s3_serial/firmware.elf": "binary",
        "firmware/esp32_mecanum_controller/lib/example/main.cpp": "example\n",
    }
    for relative, content in excluded.items():
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")
    assert metadata.source_fingerprint(tmp_path, "s3_serial") == original


def test_fingerprint_includes_selected_build_environment(tmp_path):
    _input_tree(tmp_path)
    assert metadata.source_fingerprint(tmp_path, "s3_serial") != metadata.source_fingerprint(
        tmp_path, "s3_diagnostic"
    )


def test_generate_writes_separate_headers_for_each_environment(tmp_path):
    _input_tree(tmp_path)
    serial_header = metadata.generate(
        tmp_path, tmp_path / ".pio/build/s3_serial", "s3_serial"
    )
    diagnostic_header = metadata.generate(
        tmp_path, tmp_path / ".pio/build/s3_diagnostic", "s3_diagnostic"
    )
    serial_output = tmp_path / ".pio/build/s3_serial/firmware_build_metadata.h"
    diagnostic_output = tmp_path / ".pio/build/s3_diagnostic/firmware_build_metadata.h"
    assert serial_header["build_environment"] == "s3_serial"
    assert diagnostic_header["build_environment"] == "s3_diagnostic"
    assert serial_output.is_file() and diagnostic_output.is_file()
    assert 'kBuildEnvironment[] = "s3_serial";' in serial_output.read_text()
    assert 'kBuildEnvironment[] = "s3_diagnostic";' in diagnostic_output.read_text()
    assert not (tmp_path / "firmware/esp32_mecanum_controller/include/firmware_build_metadata.h").exists()


def test_dirty_state_tracks_only_production_input_changes(tmp_path):
    _input_tree(tmp_path)
    import subprocess

    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    subprocess.run(["git", "config", "user.email", "firmware-test@example.invalid"],
                   cwd=tmp_path, check=True)
    subprocess.run(["git", "config", "user.name", "Firmware Test"], cwd=tmp_path, check=True)
    subprocess.run(["git", "add", "."], cwd=tmp_path, check=True)
    subprocess.run(["git", "commit", "-qm", "fixture"], cwd=tmp_path, check=True)

    revision, dirty, known = metadata._git_source_state(tmp_path)
    assert revision != "unknown"
    assert dirty is False and known is True

    notes = tmp_path / "firmware/esp32_mecanum_controller/docs/notes.md"
    notes.parent.mkdir(parents=True)
    notes.write_text("docs change\n", encoding="utf-8")
    assert metadata._git_source_state(tmp_path)[1:] == (False, True)

    source = tmp_path / "firmware/esp32_mecanum_controller/src/main.cpp"
    source.write_text("int control = 2;\n", encoding="utf-8")
    assert metadata._git_source_state(tmp_path)[1:] == (True, True)
    source.write_text("int control = 1;\n", encoding="utf-8")

    for relative in (
        "firmware/esp32_mecanum_controller/scripts/build/generate_robot_config.py",
        "firmware/esp32_mecanum_controller/scripts/build/generate_build_metadata.py",
    ):
        generator = tmp_path / relative
        original = generator.read_text(encoding="utf-8")
        generator.write_text(original + "changed\n", encoding="utf-8")
        assert metadata._git_source_state(tmp_path)[1:] == (True, True)
        generator.write_text(original, encoding="utf-8")


def test_git_unavailable_keeps_fingerprint_and_reports_unknown_revision(tmp_path, monkeypatch):
    _input_tree(tmp_path)

    def no_git(*args, **kwargs):
        raise FileNotFoundError("git is unavailable")

    monkeypatch.setattr(metadata.subprocess, "run", no_git)
    identity = metadata.collect_metadata(tmp_path, "s3_serial")
    assert identity["source_revision"] == "unknown"
    assert identity["source_dirty"] is False
    assert identity["source_dirty_known"] is False
    assert len(identity["source_fingerprint"].removeprefix("sha256:")) == 64


def test_header_rendering_preserves_types_and_identity_fields():
    identity = {
        "protocol": metadata.PROTOCOL_VERSION,
        "firmware": metadata.FIRMWARE_VERSION,
        "source_revision": "unknown",
        "source_dirty": False,
        "source_dirty_known": False,
        "build_environment": "s3_serial",
        "source_fingerprint": "sha256:" + "a" * 64,
    }
    rendered = metadata.render_header(identity)
    assert "kControlRevision = 2;" in rendered
    assert 'kSourceDirty = false;' in rendered
    assert 'kSourceDirtyKnown = false;' in rendered
    assert 'kSourceRevision[] = "unknown";' in rendered
    assert 'kBuildEnvironment[] = "s3_serial";' in rendered
