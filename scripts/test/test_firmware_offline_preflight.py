from __future__ import annotations

import hashlib
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import firmware_offline_preflight as preflight  # noqa: E402


class FakeGenerator:
    CONTROL_REVISION = 2
    PROTOCOL_VERSION = "lds02rr-usb.v1"
    FIRMWARE_VERSION = "orc-lds02rr-7"

    def __init__(self):
        self.revision = "a" * 40
        self.dirty = False
        self.dirty_known = True
        self.token = "source-a"

    def _git_source_state(self, _repo_root):
        return self.revision, self.dirty, self.dirty_known

    def source_fingerprint(self, _repo_root, environment):
        value = hashlib.sha256(f"{self.token}:{environment}".encode()).hexdigest()
        return "sha256:" + value

    def production_input_paths(self, repo_root):
        return [repo_root / "firmware/esp32_mecanum_controller/src/control.cpp"]

    def collect_metadata(self, repo_root, environment):
        return {
            "protocol": self.PROTOCOL_VERSION,
            "firmware": self.FIRMWARE_VERSION,
            "firmware_control_revision": self.CONTROL_REVISION,
            "source_revision": self.revision,
            "source_dirty": self.dirty,
            "source_dirty_known": self.dirty_known,
            "build_environment": environment,
            "source_fingerprint": self.source_fingerprint(repo_root, environment),
        }


def _make_repo(root: Path, *, dashboard_dependencies=True) -> Path:
    (root / "firmware/esp32_mecanum_controller").mkdir(parents=True)
    (root / "firmware/esp32_mecanum_controller/platformio.ini").write_text(
        """[platformio]
boards_dir = boards

[env:native]
platform = native
test_framework = googletest

[orc_common]
platform = espressif32 @ 6.12.0
board = yolo_uno
framework = arduino
lib_deps = madhephaestus/ESP32Servo @ ^3.0.8

[env:s3_serial]
extends = orc_common

[env:s3_diagnostic]
extends = orc_common

[env:s3_wheel_test]
extends = orc_common
""",
        encoding="utf-8",
    )
    source = root / "firmware/esp32_mecanum_controller/src/control.cpp"
    source.parent.mkdir(parents=True)
    source.write_text("// fixture\n", encoding="utf-8")
    if dashboard_dependencies:
        (root / "dashboard/node_modules").mkdir(parents=True)
    boards = root / "firmware/esp32_mecanum_controller/boards"
    boards.mkdir()
    (boards / "yolo_uno.json").write_text(
        '{"build":{"mcu":"esp32s3"}}', encoding="utf-8"
    )
    for environment in ("native", *preflight.FIRMWARE_ENVS):
        dependency = "googletest" if environment == "native" else "ESP32Servo"
        (root / "firmware/esp32_mecanum_controller/.pio/libdeps" / environment / dependency).mkdir(
            parents=True
        )
    return root


def _make_platformio_core(root: Path) -> Path:
    native = root / "platforms/native"
    esp32 = root / "platforms/espressif32"
    native.mkdir(parents=True)
    esp32.mkdir(parents=True)
    (native / "platform.json").write_text(
        '{"name":"native","version":"1.2.1","packages":{}}', encoding="utf-8"
    )
    manifest = {
        "name": "espressif32",
        "version": "6.12.0",
        "frameworks": {"arduino": {"package": "framework-arduinoespressif32"}},
        "packages": {
            "toolchain-xtensa-esp32": {"optional": False},
            "toolchain-xtensa-esp32s3": {"optional": True},
            "tool-esptoolpy": {"optional": False},
        },
    }
    (esp32 / "platform.json").write_text(json.dumps(manifest), encoding="utf-8")
    (root / "packages/tool-scons").mkdir(parents=True)
    return root


def _pio_inventory_output(environment: str) -> str:
    if environment == "native":
        return """Resolving native dependencies...
Platform native @ 1.2.1 (required: native)
├── contrib-piohome @ 3.4.4 (required: platformio/contrib-piohome)
├── framework-arduinoespressif32 @ 3.20017.241212+sha.dcc1105b (required: platformio/framework-arduinoespressif32)
└── tool-scons @ 4.40801.0 (required: platformio/tool-scons)
"""
    return """Resolving s3_serial dependencies...
Platform espressif32 @ 6.12.0 (required: espressif32 @ 6.12.0)
├── framework-arduinoespressif32 @ 3.20017.241212+sha.dcc1105b (required: platformio/framework-arduinoespressif32 @ ~3.20017.0)
├── tool-esptoolpy @ 2.40900.250804 (required: platformio/tool-esptoolpy @ ~2.40900.0)
└── toolchain-xtensa-esp32s3 @ 8.4.0+2021r2-patch5 (required: espressif/toolchain-xtensa-esp32s3 @ 8.4.0+2021r2-patch5)

Libraries
└── ESP32Servo @ 3.2.1 (required: madhephaestus/ESP32Servo @ ^3.0.8)
""".replace("s3_serial", environment)


def _render_header(metadata):
    return f'''#pragma once
inline constexpr int kControlRevision = {metadata["firmware_control_revision"]};
inline constexpr char kProtocol[] = "{metadata["protocol"]}";
inline constexpr char kFirmware[] = "{metadata["firmware"]}";
inline constexpr char kSourceRevision[] = "{metadata["source_revision"]}";
inline constexpr bool kSourceDirty = {str(metadata["source_dirty"]).lower()};
inline constexpr bool kSourceDirtyKnown = {str(metadata["source_dirty_known"]).lower()};
inline constexpr char kBuildEnvironment[] = "{metadata["build_environment"]}";
inline constexpr char kSourceFingerprint[] = "{metadata["source_fingerprint"]}";
'''


def _write_fake_build(repo_root: Path, build_dir: Path, generator: FakeGenerator, environment: str,
                      *, binary_mode: str = "valid"):
    destination = build_dir / environment
    destination.mkdir(parents=True, exist_ok=True)
    metadata = generator.collect_metadata(repo_root, environment)
    (destination / preflight.METADATA_HEADER).write_text(_render_header(metadata), encoding="utf-8")
    binary = destination / "firmware.bin"
    if binary_mode == "valid":
        identity = [
            b"firmware=", metadata["firmware"].encode(),
            b"protocol=", metadata["protocol"].encode(),
            b"firmware_control_revision=", b"source_revision=", metadata["source_revision"].encode(),
            b"source_dirty=", b"true" if metadata["source_dirty"] else b"false",
            b"source_dirty_known=", b"true" if metadata["source_dirty_known"] else b"false",
            b"build_environment=", environment.encode(),
            b"source_fingerprint=", metadata["source_fingerprint"].encode(),
        ]
        binary.write_bytes(b"\xe9\0\0\0\0\0\0\0" + b"\0".join(identity))
    elif binary_mode == "corrupt":
        binary.write_bytes(b"\xe9" + b"\0" * 64)
    elif binary_mode == "invalid_magic":
        binary.write_bytes(b"truncated image without ESP image magic")
    elif binary_mode != "missing":
        raise AssertionError(binary_mode)
    (destination / "firmware.elf").write_bytes(b"optional ELF")


def _success_runner(repo_root: Path, build_dir: Path, generator: FakeGenerator, *,
                    mutate_after_last_build: str | None = None, first_exit: int = 0,
                    binary_mode: str = "valid"):
    commands = []

    def runner(command, cwd, environment):
        command = list(command)
        commands.append((command, Path(cwd), environment))
        if first_exit and "test" in command and "native" in command:
            return SimpleNamespace(returncode=first_exit, stdout="native test output", stderr="native failure")
        if "pkg" in command and "list" in command:
            environment_name = command[command.index("-e") + 1]
            return SimpleNamespace(
                returncode=0,
                stdout=_pio_inventory_output(environment_name),
                stderr="",
            )
        if "run" in command and "-e" in command:
            environment_name = command[command.index("-e") + 1]
            mode = binary_mode if environment_name == preflight.FIRMWARE_ENVS[0] else "valid"
            _write_fake_build(repo_root, build_dir, generator, environment_name, binary_mode=mode)
            if mutate_after_last_build and environment_name == preflight.FIRMWARE_ENVS[-1]:
                if mutate_after_last_build == "head":
                    generator.revision = "b" * 40
                elif mutate_after_last_build == "source":
                    generator.token = "source-b"
        if "pytest" in command:
            output = "3 passed"
        elif "test" in command and "run" not in command:
            output = "[  PASSED  ] 3 tests."
        elif "run" in command and "test" in command:
            output = "Tests 3 passed"
        else:
            output = "ok"
        return SimpleNamespace(returncode=0, stdout=output, stderr="")

    return runner, commands


def _execute(tmp_path, *, skip_dashboard=False, first_exit=0, binary_mode="valid",
             mutate_after_last_build=None):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    platformio_core_dir = _make_platformio_core(tmp_path / "pio home")
    build_dir = tmp_path / "build cache"
    output_parent = tmp_path / "run output"
    runner, commands = _success_runner(
        repo_root,
        build_dir,
        generator,
        mutate_after_last_build=mutate_after_last_build,
        first_exit=first_exit,
        binary_mode=binary_mode,
    )
    result = preflight.run_preflight(
        repo_root,
        python_command="python with spaces.exe",
        pio_command=["platformio with spaces.exe"],
        npm_command="npm.cmd",
        build_dir=build_dir,
        output_parent=output_parent,
        skip_dashboard=skip_dashboard,
        runner=runner,
        generator=generator,
        platformio_core_dir=platformio_core_dir,
        timestamp="test-run",
    )
    return result, commands, generator


def _manifest(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def test_fails_fast_and_writes_nonzero_partial_manifest(tmp_path):
    (code, manifest_path), commands, _generator = _execute(tmp_path, first_exit=17)
    manifest = _manifest(manifest_path)

    assert code == 1
    assert manifest["offline_ready"] is False
    assert manifest["hardware_verified"] is False
    assert len(commands) == 5
    checks = {check["id"]: check for check in manifest["checks"]}
    assert checks["firmware_native_tests"]["status"] == "failed"
    assert checks["firmware_native_tests"]["exit_code"] == 17
    assert checks["vehicle_lidar_pytests"]["status"] == "not_run"
    assert checks["pio_dependency_inventory_native"]["status"] == "passed"
    assert checks["source_integrity_final"]["status"] == "passed"
    log = (manifest_path.parent / checks["firmware_native_tests"]["log"]).read_text()
    assert "STDOUT" in log
    assert "STDERR" in log
    assert "CHECK RESULT" in log
    assert '"exit_code": 17' in log
    assert "duration_seconds" in log


def test_success_exit_without_any_passing_native_test_is_not_green(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    platformio_core_dir = _make_platformio_core(tmp_path / "pio home")
    calls = []

    def runner(command, cwd, environment):
        calls.append(list(command))
        if "pkg" in command and "list" in command:
            env_name = command[command.index("-e") + 1]
            return SimpleNamespace(returncode=0, stdout=_pio_inventory_output(env_name), stderr="")
        return SimpleNamespace(returncode=0, stdout="PlatformIO completed.", stderr="")

    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=tmp_path / "build",
        output_parent=tmp_path / "output",
        runner=runner,
        generator=generator,
        platformio_core_dir=platformio_core_dir,
        timestamp="zero-tests",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert len(calls) == 5
    assert checks["firmware_native_tests"]["status"] == "failed"
    assert checks["firmware_native_tests"]["exit_code"] == 0
    assert "no passing tests" in checks["firmware_native_tests"]["message"]


def test_missing_pytest_reports_manual_interpreter_fix(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    platformio_core_dir = _make_platformio_core(tmp_path / "pio home")
    commands = []

    def runner(command, cwd, environment):
        command = list(command)
        commands.append(command)
        if "pkg" in command and "list" in command:
            env_name = command[command.index("-e") + 1]
            return SimpleNamespace(returncode=0, stdout=_pio_inventory_output(env_name), stderr="")
        if "pytest" in command:
            return SimpleNamespace(returncode=1, stdout="", stderr="No module named pytest")
        if "test" in command and "native" in command:
            return SimpleNamespace(returncode=0, stdout="[  PASSED  ] 1 test.", stderr="")
        return SimpleNamespace(returncode=0, stdout="ok", stderr="")

    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="Python With Spaces.exe",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=tmp_path / "build",
        output_parent=tmp_path / "output",
        runner=runner,
        generator=generator,
        platformio_core_dir=platformio_core_dir,
        timestamp="missing-pytest",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert checks["vehicle_lidar_pytests"]["status"] == "failed"
    assert "pytest is missing" in checks["vehicle_lidar_pytests"]["message"]
    assert "Python With Spaces.exe" in checks["vehicle_lidar_pytests"]["message"]
    assert checks["firmware_metadata_pytests"]["status"] == "not_run"
    assert len(commands) == 6


def test_command_plan_contains_only_fixed_offline_commands_and_handles_spaces(tmp_path):
    repo_root = _make_repo(tmp_path / "robot root with spaces")
    config = tmp_path / "output path with spaces" / "platformio.ini"
    plan = preflight.build_command_plan(
        repo_root,
        "C:/Python Path/python.exe",
        ["C:/PlatformIO Path/platformio.exe"],
        "C:/Node Path/npm.cmd",
        config,
    )

    commands = [item["command"] for item in plan]
    plan_by_id = {item["id"]: item for item in plan}
    forbidden = {"upload", "monitor", "device", "--upload-port", "COM5"}
    assert all(not (forbidden & {part.lower() for part in command}) for command in commands)
    assert commands[0][0] == "C:/PlatformIO Path/platformio.exe"
    lidar_command = plan_by_id["vehicle_lidar_pytests"]["command"]
    native_command = plan_by_id["firmware_native_tests"]["command"]
    assert "C:/Python Path/python.exe" in lidar_command
    assert str(repo_root / preflight.LIDAR_TEST_PATH) in lidar_command
    assert str(config) in native_command
    assert plan_by_id["vehicle_lidar_pytests"]["cwd"] == repo_root.resolve()
    assert "PYTHONPATH" in plan_by_id["vehicle_lidar_pytests"]["environment"]
    assert (plan_by_id["firmware_metadata_pytests"]["environment"] or {}).get("PYTHONPATH") == os.environ.get("PYTHONPATH")
    assert plan_by_id["pio_dependency_inventory_native"]["environment"]["PYTHONIOENCODING"] == "utf-8"
    assert plan_by_id["firmware_native_tests"]["environment"]["PYTHONUTF8"] == "1"
    assert [
        command[command.index("-e") + 1]
        for command in commands
        if "run" in command and "-e" in command
    ] == list(preflight.FIRMWARE_ENVS)


@pytest.mark.parametrize("change", ["source", "head"])
def test_source_or_head_change_during_run_fails_final_integrity(tmp_path, change):
    (code, manifest_path), _commands, _generator = _execute(
        tmp_path, mutate_after_last_build=change
    )
    manifest = _manifest(manifest_path)

    assert code == 1
    assert manifest["offline_ready"] is False
    checks = {check["id"]: check for check in manifest["checks"]}
    assert checks["source_integrity_final"]["status"] == "failed"
    assert "changed during the run" in checks["source_integrity_final"]["message"]


def test_dirty_production_source_is_reported_and_does_not_build(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    generator.dirty = True
    calls = []

    def runner(command, cwd, environment):
        calls.append(list(command))
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=tmp_path / "build",
        output_parent=tmp_path / "output",
        runner=runner,
        generator=generator,
        timestamp="dirty-source",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert calls == []
    assert manifest["source"]["source_dirty"] is True
    assert checks["source_snapshot"]["status"] == "failed"
    assert checks["firmware_native_tests"]["status"] == "not_run"
    assert manifest["offline_ready"] is False


@pytest.mark.parametrize("binary_mode", ["missing", "corrupt", "invalid_magic"])
def test_missing_or_corrupt_binary_fails_identity_and_keeps_partial_report(tmp_path, binary_mode):
    (code, manifest_path), commands, _generator = _execute(tmp_path, binary_mode=binary_mode)
    manifest = _manifest(manifest_path)

    assert code == 1
    assert manifest["offline_ready"] is False
    checks = {check["id"]: check for check in manifest["checks"]}
    assert checks["firmware_build_s3_serial"]["status"] == "passed"
    assert checks["firmware_identity_s3_serial"]["status"] == "failed"
    assert checks["firmware_build_s3_diagnostic"]["status"] == "not_run"
    assert "s3_serial" not in manifest["artifacts"]
    assert len(commands) == 11  # dependency inventories, host/dashboard checks, and one firmware build


def test_metadata_identity_mismatch_fails_closed(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    build_dir = tmp_path / "build"
    output_parent = tmp_path / "output"
    commands = []

    def runner(command, cwd, environment):
        command = list(command)
        commands.append(command)
        if "pkg" in command and "list" in command:
            env_name = command[command.index("-e") + 1]
            output = _pio_inventory_output(env_name)
            return SimpleNamespace(returncode=0, stdout=output, stderr="")
        if "run" in command and "-e" in command:
            environment_name = command[command.index("-e") + 1]
            _write_fake_build(repo_root, build_dir, generator, environment_name)
            if environment_name == "s3_serial":
                header = build_dir / environment_name / preflight.METADATA_HEADER
                header.write_text(header.read_text(encoding="utf-8").replace("s3_serial", "wrong_env"), encoding="utf-8")
        if "pytest" in command:
            output = "3 passed"
        elif "test" in command and "run" not in command:
            output = "[  PASSED  ] 3 tests."
        elif "run" in command and "test" in command:
            output = "Tests 3 passed"
        else:
            output = "ok"
        return SimpleNamespace(returncode=0, stdout=output, stderr="")

    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=build_dir,
        output_parent=output_parent,
        runner=runner,
        generator=generator,
        platformio_core_dir=_make_platformio_core(tmp_path / "pio home"),
        timestamp="mismatch",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert checks["firmware_identity_s3_serial"]["status"] == "failed"
    assert "build_environment" in checks["firmware_identity_s3_serial"]["message"]
    assert manifest["offline_ready"] is False


def test_missing_platformio_package_fails_before_tests_or_builds(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    generator = FakeGenerator()
    build_dir = tmp_path / "build"
    output_parent = tmp_path / "output"
    commands = []

    def runner(command, cwd, environment):
        command = list(command)
        commands.append(command)
        if "pkg" in command and "list" in command:
            env_name = command[command.index("-e") + 1]
            output = _pio_inventory_output(env_name)
            if env_name == "s3_serial":
                output = "\n".join(
                    line
                    for line in output.splitlines()
                    if "toolchain-xtensa-esp32s3" not in line
                )
            return SimpleNamespace(returncode=0, stdout=output, stderr="")
        return SimpleNamespace(returncode=0, stdout="[  PASSED  ] 1 test.", stderr="")

    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=build_dir,
        output_parent=output_parent,
        runner=runner,
        generator=generator,
        platformio_core_dir=_make_platformio_core(tmp_path / "pio home"),
        timestamp="missing-package",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert [command[command.index("-e") + 1] for command in commands] == [
        "native", "s3_serial"
    ]
    assert checks["pio_dependency_inventory_s3_serial"]["status"] == "failed"
    assert "toolchain-xtensa-esp32s3" in checks["pio_dependency_inventory_s3_serial"]["message"]
    assert "Install them manually" in checks["pio_dependency_inventory_s3_serial"]["message"]
    assert checks["firmware_native_tests"]["status"] == "not_run"
    assert manifest["offline_ready"] is False


def test_explicit_dashboard_skip_is_recorded_and_never_full_ready(tmp_path):
    (code, manifest_path), commands, _generator = _execute(tmp_path, skip_dashboard=True)
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert manifest["dashboard_skipped"] is True
    assert manifest["offline_ready"] is False
    assert [checks[name]["status"] for name in ("dashboard_tests", "dashboard_lint", "dashboard_build")] == [
        "skipped", "skipped", "skipped"
    ]
    assert not any(command[0] == "npm.cmd" for command, _cwd, _env in commands)


def test_success_copies_per_environment_artifacts_and_hashes(tmp_path):
    (code, manifest_path), commands, _generator = _execute(tmp_path)
    manifest = _manifest(manifest_path)

    assert code == 0
    assert manifest["offline_ready"] is True
    assert manifest["hardware_verified"] is False
    assert "ready_to_drive" not in manifest
    assert len(commands) == 13
    assert set(manifest["artifacts"]) == set(preflight.FIRMWARE_ENVS)
    assert manifest["platformio_packages"]["s3_serial"]["status"] == "available"
    assert manifest["platformio_packages"]["s3_serial"]["platform"] == {
        "name": "espressif32",
        "version": "6.12.0",
    }
    assert manifest["platformio_packages"]["s3_serial"]["installed_packages"]["ESP32Servo"] == "3.2.1"
    assert manifest["platformio_packages"]["native"]["installed_packages"]["tool-scons"] == "4.40801.0"
    for environment in preflight.FIRMWARE_ENVS:
        artifact = manifest["artifacts"][environment]
        binary_path = manifest_path.parent / artifact["firmware_bin"]["path"]
        header_path = manifest_path.parent / artifact["generated_metadata_header"]["path"]
        assert binary_path.is_file()
        assert header_path.is_file()
        assert artifact["firmware_bin"]["sha256"].startswith("sha256:")
        assert manifest["expected_hello_identity"][environment]["build_environment"] == environment
        assert (manifest_path.parent / "artifacts" / environment / "firmware.elf").is_file()


def test_missing_platformio_fails_without_invoking_a_command(tmp_path):
    repo_root = _make_repo(tmp_path / "robot")
    runner, commands = _success_runner(repo_root, tmp_path / "build", FakeGenerator())
    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=None,
        npm_command="npm",
        build_dir=tmp_path / "build",
        output_parent=tmp_path / "output",
        runner=runner,
        generator=FakeGenerator(),
        timestamp="no-pio",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert commands == []
    assert checks["pio_dependency_inventory_native"]["status"] == "failed"
    assert "PlatformIO was not found" in checks["pio_dependency_inventory_native"]["message"]


def test_missing_dashboard_dependencies_fail_without_installing_them(tmp_path):
    repo_root = _make_repo(tmp_path / "robot", dashboard_dependencies=False)
    generator = FakeGenerator()
    runner, commands = _success_runner(repo_root, tmp_path / "build", generator)
    code, manifest_path = preflight.run_preflight(
        repo_root,
        python_command="python",
        pio_command=["pio"],
        npm_command="npm",
        build_dir=tmp_path / "build",
        output_parent=tmp_path / "output",
        runner=runner,
        generator=generator,
        platformio_core_dir=_make_platformio_core(tmp_path / "pio home"),
        timestamp="no-dashboard-deps",
    )
    manifest = _manifest(manifest_path)
    checks = {check["id"]: check for check in manifest["checks"]}

    assert code == 1
    assert checks["dashboard_tests"]["status"] == "failed"
    assert "never installs dependencies" in checks["dashboard_tests"]["message"]
    assert not any(command[0] == "npm" for command, _cwd, _env in commands)
