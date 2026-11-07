#!/usr/bin/env python3
"""Run offline firmware, host, and dashboard checks and collect firmware artifacts.

This runner only invokes fixed test/build commands. It has no serial, USB,
network, upload, or monitor operations. It does not install dependencies or
remove existing files.
"""

from __future__ import annotations

import argparse
import datetime as _datetime
import hashlib
import importlib.util
import json
import os
import re
import shutil
import sys
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Sequence


FIRMWARE_ENVS = ("s3_serial", "s3_diagnostic", "s3_wheel_test")
LIDAR_TEST_PATH = Path("ros2_ws/src/vehicle_lidar/test")
FIRMWARE_METADATA_TEST = Path(
    "firmware/esp32_mecanum_controller/scripts/build/test_generate_build_metadata.py"
)
FIRMWARE_ROOT = Path("firmware/esp32_mecanum_controller")
DASHBOARD_ROOT = Path("dashboard")
ELF_ARTIFACT_MAX_BYTES = 25 * 1024 * 1024
METADATA_HEADER = "firmware_build_metadata.h"
OPTIONAL_FLASH_COMPONENTS = {
    "bootloader.bin": "bootloader",
    "partitions.bin": "partition_table",
    "boot_app0.bin": "boot_app0",
}

CheckRunner = Callable[[Sequence[str], Path, dict[str, str] | None], Any]


def repository_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _load_metadata_generator(repo_root: Path) -> Any:
    path = repo_root / FIRMWARE_ROOT / "scripts/build/generate_build_metadata.py"
    spec = importlib.util.spec_from_file_location("firmware_build_metadata_generator", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load firmware metadata generator at {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _capture_source_state(repo_root: Path, generator: Any) -> dict[str, Any]:
    revision, dirty, dirty_known = generator._git_source_state(repo_root)
    fingerprints = {
        environment: generator.source_fingerprint(repo_root, environment)
        for environment in FIRMWARE_ENVS
    }
    return {
        "source_revision": revision,
        "source_dirty": dirty,
        "source_dirty_known": dirty_known,
        "firmware_control_revision": int(generator.CONTROL_REVISION),
        "fingerprints": fingerprints,
        "verified_source_code": [
            path.relative_to(repo_root).as_posix()
            for path in generator.production_input_paths(repo_root)
        ],
    }


def _escape_ini_path(path: Path) -> str:
    # PlatformIO accepts forward slashes on Windows, including paths with spaces.
    return str(path.resolve()).replace("\\", "/").replace("%", "%%")


def _write_project_config(repo_root: Path, output_dir: Path, build_dir: Path) -> Path:
    source = repo_root / FIRMWARE_ROOT / "platformio.ini"
    text = source.read_text(encoding="utf-8")
    match = re.search(r"(?m)^\[platformio\][ \t]*", text)
    if match is None:
        raise RuntimeError("platformio.ini is missing its [platformio] section")
    line_end = text.find("\n", match.end())
    if line_end < 0:
        configured = text + f"\nbuild_dir = {_escape_ini_path(build_dir)}\n"
    else:
        configured = (
            text[: line_end + 1]
            + f"build_dir = {_escape_ini_path(build_dir)}\n"
            + text[line_end + 1 :]
        )
    output = output_dir / "platformio.ini"
    output.write_text(configured, encoding="utf-8", newline="\n")
    return output


def _pythonpath_for_lidar(repo_root: Path) -> dict[str, str]:
    environment = os.environ.copy()
    package_path = str((repo_root / "ros2_ws/src/vehicle_lidar").resolve())
    existing = environment.get("PYTHONPATH", "")
    environment["PYTHONPATH"] = os.pathsep.join(
        value for value in (package_path, existing) if value
    )
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    return environment


def _python_test_environment() -> dict[str, str]:
    environment = os.environ.copy()
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    return environment


def _platformio_environment() -> dict[str, str]:
    environment = os.environ.copy()
    environment["PYTHONIOENCODING"] = "utf-8"
    environment["PYTHONUTF8"] = "1"
    return environment


def _platformio_core_dir() -> Path:
    configured = os.environ.get("PLATFORMIO_CORE_DIR")
    return Path(configured).expanduser().resolve() if configured else (Path.home() / ".platformio")


def _read_ini_options(path: Path) -> dict[str, dict[str, list[str]]]:
    relevant = {
        "extends",
        "platform",
        "framework",
        "board",
        "lib_deps",
        "platform_packages",
        "test_framework",
        "boards_dir",
    }
    sections: dict[str, dict[str, list[str]]] = {}
    current_section: str | None = None
    continuation_key: str | None = None
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        stripped = raw_line.strip()
        if not stripped or stripped.startswith(("#", ";")):
            continue
        section_match = re.fullmatch(r"\[([^\]]+)\]", stripped)
        if section_match:
            current_section = section_match.group(1).strip()
            sections.setdefault(current_section, {})
            continuation_key = None
            continue
        if current_section is None:
            continue
        if "=" in stripped:
            key, value = (part.strip() for part in stripped.split("=", 1))
            continuation_key = key if key in relevant else None
            if continuation_key:
                sections[current_section].setdefault(key, []).append(value)
            continue
        if raw_line[:1].isspace() and continuation_key in {"lib_deps", "platform_packages"}:
            sections[current_section].setdefault(continuation_key, []).append(stripped)
    return sections


def _effective_pio_options(
    sections: dict[str, dict[str, list[str]]], environment: str
) -> dict[str, list[str]]:
    effective: dict[str, list[str]] = {}
    visited: set[str] = set()

    def apply(section_name: str) -> None:
        if section_name in visited or section_name not in sections:
            return
        visited.add(section_name)
        section = sections[section_name]
        for parent_value in section.get("extends", []):
            for parent in parent_value.replace(",", " ").split():
                parent_section = parent if parent in sections else f"env:{parent}"
                apply(parent_section)
        effective.update(section)

    apply(f"env:{environment}")
    return effective


def _pio_package_requirements(
    repo_root: Path, environment: str, core_dir: Path
) -> tuple[dict[str, Any], set[str], list[str]]:
    project_config = repo_root / FIRMWARE_ROOT / "platformio.ini"
    sections = _read_ini_options(project_config)
    options = _effective_pio_options(sections, environment)
    platform_spec = options.get("platform", [""])[-1]
    platform_name = platform_spec.split("@", 1)[0].strip()
    if not platform_name:
        raise ValueError(f"{environment} has no effective PlatformIO platform")
    platform_manifest_path = core_dir / "platforms" / platform_name / "platform.json"
    if not platform_manifest_path.is_file():
        raise FileNotFoundError(
            f"PlatformIO platform {platform_name!r} is missing under {core_dir / 'platforms'}"
        )
    platform_manifest = json.loads(platform_manifest_path.read_text(encoding="utf-8"))
    installed_platform_version = str(platform_manifest.get("version", ""))
    requested_version = platform_spec.partition("@")[2].strip()
    if requested_version and not any(operator in requested_version for operator in "^~<>*"):
        if installed_platform_version != requested_version:
            raise ValueError(
                f"PlatformIO platform {platform_name} is {installed_platform_version or 'unversioned'}; "
                f"{environment} requires {requested_version}"
            )

    required_packages = {platform_name}
    if environment == "native":
        required_packages.add("tool-scons")
    package_specs = platform_manifest.get("packages", {})
    for package_name, package_spec in package_specs.items():
        if not package_spec.get("optional", False) and not package_name.startswith("toolchain-"):
            required_packages.add(package_name)

    board_name = options.get("board", [""])[-1].strip()
    boards_dir = sections.get("platformio", {}).get("boards_dir", ["boards"])[-1].strip()
    board_path = repo_root / FIRMWARE_ROOT / boards_dir / f"{board_name}.json"
    mcu = ""
    if board_name:
        if not board_path.is_file():
            raise FileNotFoundError(f"PlatformIO board definition is missing: {board_path}")
        board_data = json.loads(board_path.read_text(encoding="utf-8"))
        mcu = str(board_data.get("build", {}).get("mcu", "")).lower()
        if not mcu:
            raise ValueError(f"PlatformIO board {board_name!r} does not declare build.mcu")
        toolchains = [
            name
            for name in package_specs
            if name.startswith("toolchain-") and mcu in name.lower()
        ]
        if toolchains:
            required_packages.add(max(toolchains, key=len))
        else:
            raise ValueError(f"No PlatformIO toolchain package matches board MCU {mcu!r}")

    framework = options.get("framework", [""])[-1].strip()
    if framework:
        framework_spec = platform_manifest.get("frameworks", {}).get(framework)
        if not framework_spec:
            raise ValueError(f"PlatformIO platform {platform_name} has no {framework!r} framework")
        framework_package = framework_spec.get("package")
        if framework_package:
            required_packages.add(framework_package)

    library_names = []
    for dependency in options.get("lib_deps", []):
        specification = dependency.split("@", 1)[0].strip()
        if specification:
            if specification.startswith(("http://", "https://", "git+")):
                raise ValueError(
                    f"Cannot determine the installed library name for {environment}: {specification}"
                )
            library_name = specification.rstrip("/").split("/")[-1]
            required_packages.add(library_name)
            library_names.append(library_name)

    for dependency in options.get("platform_packages", []):
        specification = dependency.split("@", 1)[0].strip()
        if specification:
            package_name = specification.rstrip("/").split("/")[-1]
            required_packages.add(package_name)

    if options.get("test_framework", [""])[-1].strip().lower() == "googletest":
        google_test_path = repo_root / FIRMWARE_ROOT / ".pio/libdeps/native/googletest"
        if not google_test_path.is_dir():
            raise FileNotFoundError(
                f"PlatformIO GoogleTest is missing at {google_test_path}; install it manually before rerunning."
            )

    scons_path = core_dir / "packages" / "tool-scons"
    if not scons_path.is_dir():
        raise FileNotFoundError(
            f"PlatformIO build tool tool-scons is missing at {scons_path}; install it manually before rerunning."
        )

    return (
        {
            "platform": {"name": platform_name, "version": installed_platform_version},
            "required_packages": sorted(required_packages),
            "libraries": sorted(set(library_names)),
            "test_framework": options.get("test_framework", [""])[-1].strip() or None,
        },
        required_packages,
        library_names,
    )


def _parse_pio_package_inventory(output: str) -> dict[str, Any]:
    clean = re.sub(r"\x1b\[[0-9;]*m", "", output)
    installed: dict[str, str] = {}
    platform = None
    line_pattern = re.compile(r"([A-Za-z0-9_.+-]+)\s+@\s+([^\s()]+)")
    for line in clean.splitlines():
        match = line_pattern.search(line)
        if match is None:
            continue
        name, version = match.groups()
        if re.search(r"\bPlatform\s+" + re.escape(name) + r"\s+@", line):
            platform = {"name": name, "version": version}
        else:
            installed[name] = version
    return {"platform": platform, "installed_packages": installed}


def build_command_plan(
    repo_root: Path,
    python_command: str,
    pio_command: Sequence[str],
    npm_command: str,
    project_config: Path,
    *,
    skip_dashboard: bool = False,
) -> list[dict[str, Any]]:
    """Build the fixed, offline-only command list used by the runner."""

    firmware_dir = (repo_root / FIRMWARE_ROOT).resolve()
    project_options = ["--project-dir", str(firmware_dir), "--project-conf", str(project_config)]
    plan: list[dict[str, Any]] = [
        *[
            {
                "id": f"pio_dependency_inventory_{environment}",
                "command": [
                    *pio_command,
                    "pkg",
                    "list",
                    "-e",
                    environment,
                    "--project-dir",
                    str(firmware_dir),
                ],
                "cwd": firmware_dir,
                "environment": _platformio_environment(),
                "pio_environment": environment,
            }
            for environment in ("native", *FIRMWARE_ENVS)
        ],
        {
            "id": "firmware_native_tests",
            "command": [
                *pio_command,
                "test",
                "-e",
                "native",
                "--without-uploading",
                *project_options,
            ],
            "cwd": firmware_dir,
            "environment": _platformio_environment(),
        },
        {
            "id": "vehicle_lidar_pytests",
            "command": [
                python_command,
                "-m",
                "pytest",
                "-q",
                str(repo_root / LIDAR_TEST_PATH),
            ],
            "cwd": repo_root,
            "environment": _pythonpath_for_lidar(repo_root),
        },
        {
            "id": "firmware_metadata_pytests",
            "command": [
                python_command,
                "-m",
                "pytest",
                "-q",
                str(repo_root / FIRMWARE_METADATA_TEST),
            ],
            "cwd": repo_root,
            "environment": _python_test_environment(),
        },
    ]

    dashboard_commands = (
        ("dashboard_tests", "test"),
        ("dashboard_lint", "lint"),
        ("dashboard_build", "build"),
    )
    for check_id, script_name in dashboard_commands:
        plan.append(
            {
                "id": check_id,
                "command": [npm_command, "run", script_name],
                "cwd": (repo_root / DASHBOARD_ROOT).resolve(),
                "environment": None,
                "skipped": skip_dashboard,
            }
        )

    for environment in FIRMWARE_ENVS:
        plan.append(
            {
                "id": f"firmware_build_{environment}",
                "command": [
                    *pio_command,
                    "run",
                    "-e",
                    environment,
                    "--disable-auto-clean",
                    *project_options,
                ],
                "cwd": firmware_dir,
                "environment": _platformio_environment(),
                "firmware_environment": environment,
            }
        )
    return plan


def _parse_header(path: Path) -> dict[str, Any]:
    content = path.read_text(encoding="utf-8")
    patterns = {
        "firmware_control_revision": r"kControlRevision\s*=\s*(\d+)\s*;",
        "protocol": r'kProtocol\[\]\s*=\s*"([^"\r\n]*)"\s*;',
        "firmware": r'kFirmware\[\]\s*=\s*"([^"\r\n]*)"\s*;',
        "source_revision": r'kSourceRevision\[\]\s*=\s*"([^"\r\n]*)"\s*;',
        "source_dirty": r"kSourceDirty\s*=\s*(true|false)\s*;",
        "source_dirty_known": r"kSourceDirtyKnown\s*=\s*(true|false)\s*;",
        "build_environment": r'kBuildEnvironment\[\]\s*=\s*"([^"\r\n]*)"\s*;',
        "source_fingerprint": r'kSourceFingerprint\[\]\s*=\s*"([^"\r\n]*)"\s*;',
    }
    values: dict[str, Any] = {}
    for key, pattern in patterns.items():
        match = re.search(pattern, content)
        if match is None:
            raise ValueError(f"generated metadata is missing {key}")
        value: Any = match.group(1)
        if key == "firmware_control_revision":
            value = int(value)
        elif key in {"source_dirty", "source_dirty_known"}:
            value = value == "true"
        values[key] = value
    return values


def _expected_identity(source_state: dict[str, Any], environment: str, metadata: dict[str, Any]) -> dict[str, Any]:
    return {
        "protocol": metadata["protocol"],
        "firmware": metadata["firmware"],
        "firmware_control_revision": source_state["firmware_control_revision"],
        "source_revision": source_state["source_revision"],
        "source_dirty": source_state["source_dirty"],
        "source_dirty_known": source_state["source_dirty_known"],
        "build_environment": environment,
        "source_fingerprint": source_state["fingerprints"][environment],
    }


def _boot_identity_needles(identity: dict[str, Any]) -> list[bytes]:
    # These literals are emitted by firmware_build::print_boot_identity().
    return [
        b"firmware=",
        identity["firmware"].encode("ascii"),
        b"protocol=",
        identity["protocol"].encode("ascii"),
        b"firmware_control_revision=",
        b"source_revision=",
        identity["source_revision"].encode("ascii"),
        b"source_dirty=",
        ("true" if identity["source_dirty"] else "false").encode("ascii"),
        b"source_dirty_known=",
        ("true" if identity["source_dirty_known"] else "false").encode("ascii"),
        b"build_environment=",
        identity["build_environment"].encode("ascii"),
        b"source_fingerprint=",
        identity["source_fingerprint"].encode("ascii"),
    ]


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return "sha256:" + digest.hexdigest()


def _validate_and_copy_artifacts(
    repo_root: Path,
    build_dir: Path,
    output_dir: Path,
    environment: str,
    source_state: dict[str, Any],
    generator: Any,
) -> dict[str, Any]:
    built_dir = build_dir / environment
    header = built_dir / METADATA_HEADER
    binary = built_dir / "firmware.bin"
    if not header.is_file():
        raise FileNotFoundError(f"missing generated metadata header: {header}")
    if not binary.is_file():
        raise FileNotFoundError(f"missing loadable firmware image: {binary}")
    if binary.stat().st_size < 8:
        raise ValueError(f"firmware image is empty or truncated: {binary}")

    actual = _parse_header(header)
    expected_metadata = generator.collect_metadata(repo_root, environment)
    expected = _expected_identity(source_state, environment, expected_metadata)
    for field, expected_value in expected.items():
        if actual.get(field) != expected_value:
            raise ValueError(
                f"{environment} generated metadata mismatch for {field}: "
                f"expected {expected_value!r}, got {actual.get(field)!r}"
            )

    contents = binary.read_bytes()
    if contents[0] != 0xE9:
        raise ValueError(f"{environment} firmware.bin has an invalid ESP image magic byte")
    absent = [needle.decode("ascii", errors="replace") for needle in _boot_identity_needles(expected)
              if needle not in contents]
    if absent:
        raise ValueError(
            f"{environment} firmware.bin is missing boot identity strings: "
            + ", ".join(absent)
        )

    artifact_root = output_dir / "artifacts" / environment
    artifact_root.mkdir(parents=True, exist_ok=True)
    copied_binary = artifact_root / "firmware.bin"
    copied_header = artifact_root / METADATA_HEADER
    shutil.copy2(binary, copied_binary)
    shutil.copy2(header, copied_header)
    source_binary_hash = _sha256(binary)
    copied_binary_hash = _sha256(copied_binary)
    if copied_binary_hash != source_binary_hash:
        raise ValueError(f"{environment} firmware.bin changed while it was copied")
    artifact_record: dict[str, Any] = {
        "firmware_bin": {
            "path": copied_binary.relative_to(output_dir).as_posix(),
            "bytes": copied_binary.stat().st_size,
            "sha256": copied_binary_hash,
            "role": "application_image_only_not_a_standalone_flash_image",
        },
        "generated_metadata_header": {
            "path": copied_header.relative_to(output_dir).as_posix(),
            "bytes": copied_header.stat().st_size,
            "sha256": _sha256(copied_header),
        },
    }
    flash_components = []
    for filename, role in OPTIONAL_FLASH_COMPONENTS.items():
        component = built_dir / filename
        if not component.is_file():
            continue
        copied_component = artifact_root / filename
        shutil.copy2(component, copied_component)
        flash_components.append(
            {
                "role": role,
                "path": copied_component.relative_to(output_dir).as_posix(),
                "bytes": copied_component.stat().st_size,
                "sha256": _sha256(copied_component),
            }
        )
    artifact_record["optional_flash_components"] = flash_components
    elf = built_dir / "firmware.elf"
    if elf.is_file() and elf.stat().st_size <= ELF_ARTIFACT_MAX_BYTES:
        copied_elf = artifact_root / "firmware.elf"
        shutil.copy2(elf, copied_elf)
        artifact_record["firmware_elf"] = {
            "path": copied_elf.relative_to(output_dir).as_posix(),
            "bytes": copied_elf.stat().st_size,
            "sha256": _sha256(copied_elf),
        }
    return artifact_record


def _new_check(check_id: str, *, required: bool = True) -> dict[str, Any]:
    return {
        "id": check_id,
        "required_for_offline_ready": required,
        "status": "pending",
        "command": None,
        "exit_code": None,
        "duration_seconds": None,
        "log": None,
        "message": None,
        "tests_passed": None,
    }


def _write_check_log(output_dir: Path, check_id: str, stdout: str, stderr: str) -> str:
    relative = Path("logs") / f"{check_id}.log"
    path = output_dir / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "=== STDOUT ===\n" + stdout + "\n=== STDERR ===\n" + stderr,
        encoding="utf-8",
    )
    return relative.as_posix()


def _save_manifest(output_dir: Path, manifest: dict[str, Any]) -> None:
    path = output_dir / "manifest.json"
    temporary = output_dir / "manifest.json.tmp"
    temporary.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _append_check_results(output_dir: Path, checks: dict[str, dict[str, Any]]) -> None:
    for check in checks.values():
        relative = check.get("log")
        if not relative:
            continue
        path = output_dir / relative
        if not path.is_file():
            continue
        result = {
            "status": check.get("status"),
            "exit_code": check.get("exit_code"),
            "duration_seconds": check.get("duration_seconds"),
        }
        with path.open("a", encoding="utf-8") as stream:
            stream.write("\n=== CHECK RESULT ===\n")
            stream.write(json.dumps(result, sort_keys=True) + "\n")


def _all_required_passed(manifest: dict[str, Any]) -> bool:
    required = [check for check in manifest["checks"] if check["required_for_offline_ready"]]
    return bool(required) and all(check["status"] == "passed" for check in required)


def run_preflight(
    repo_root: Path,
    *,
    python_command: str,
    pio_command: Sequence[str] | None,
    npm_command: str | None,
    build_dir: Path,
    output_parent: Path,
    skip_dashboard: bool = False,
    runner: CheckRunner | None = None,
    generator: Any | None = None,
    platformio_core_dir: Path | None = None,
    clock: Callable[[], float] = time.perf_counter,
    timestamp: str | None = None,
) -> tuple[int, Path]:
    """Run the fail-fast checks and return ``(exit_code, manifest_path)``."""

    repo_root = repo_root.resolve()
    build_dir = build_dir.resolve()
    output_parent = output_parent.resolve()
    platformio_core_dir = (platformio_core_dir or _platformio_core_dir()).resolve()
    output_parent.mkdir(parents=True, exist_ok=True)
    suffix = timestamp or _datetime.datetime.now(_datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output_dir = output_parent / f"{suffix}-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    output_dir.mkdir(parents=False, exist_ok=False)
    (output_dir / "logs").mkdir()

    check_ids = [
        "source_snapshot",
        *(f"pio_dependency_inventory_{environment}" for environment in ("native", *FIRMWARE_ENVS)),
        "firmware_native_tests",
        "vehicle_lidar_pytests",
        "firmware_metadata_pytests",
        "dashboard_tests",
        "dashboard_lint",
        "dashboard_build",
        *(f"firmware_build_{environment}" for environment in FIRMWARE_ENVS),
        *(f"firmware_identity_{environment}" for environment in FIRMWARE_ENVS),
        "source_integrity_final",
    ]
    checks = {check_id: _new_check(check_id) for check_id in check_ids}
    manifest: dict[str, Any] = {
        "schema_version": 1,
        "created_at_utc": _datetime.datetime.now(_datetime.timezone.utc).isoformat(),
        "offline_ready": False,
        "hardware_verified": False,
        "hardware_acceptance": {
            "status": "not_performed",
            "note": "Offline preflight does not verify hardware, motion, power, or serial behavior.",
        },
        "artifact_note": (
            "firmware.bin is the application image, not a universal standalone flash image. "
            "No upload is performed and this manifest assigns no flash offsets."
        ),
        "source": None,
        "expected_hello_identity": {},
        "platformio_packages": {},
        "checks": list(checks.values()),
        "artifacts": {},
        "errors": [],
        "build_cache_directory": str(build_dir),
        "output_directory": str(output_dir),
        "dashboard_skipped": bool(skip_dashboard),
    }
    for check_id in ("dashboard_tests", "dashboard_lint", "dashboard_build"):
        if skip_dashboard:
            checks[check_id].update(
                status="skipped",
                required_for_offline_ready=True,
                message="Skipped by explicit --skip-dashboard; this run cannot be fully offline-ready.",
            )
    _save_manifest(output_dir, manifest)

    run = runner or _run_command
    source_state: dict[str, Any] | None = None
    failure_seen = False
    try:
        generator = generator or _load_metadata_generator(repo_root)
        source_state = _capture_source_state(repo_root, generator)
        manifest["source"] = source_state
        if source_state["source_revision"] == "unknown" or not source_state["source_dirty_known"]:
            checks["source_snapshot"].update(status="failed", message="Git HEAD or production-source cleanliness could not be verified.")
            _write_check_log(
                output_dir,
                "source_snapshot",
                "",
                "Git HEAD or production-source cleanliness could not be verified; no checks were run.",
            )
            checks["source_snapshot"]["log"] = "logs/source_snapshot.log"
            failure_seen = True
        elif source_state["source_dirty"]:
            checks["source_snapshot"].update(
                status="failed",
                message="Firmware production inputs are dirty; commit or stabilize them before creating a ready artifact bundle.",
            )
            checks["source_snapshot"]["log"] = _write_check_log(
                output_dir,
                "source_snapshot",
                json.dumps(source_state, indent=2, sort_keys=True),
                "Firmware production inputs are dirty; no checks or builds were run.",
            )
            failure_seen = True
        else:
            checks["source_snapshot"].update(status="passed", message="Captured Git HEAD, production-input fingerprints, and dirty state.")
            checks["source_snapshot"]["log"] = _write_check_log(
                output_dir,
                "source_snapshot",
                json.dumps(source_state, indent=2, sort_keys=True),
                "",
            )

        project_config = _write_project_config(repo_root, output_dir, build_dir)
        plan = build_command_plan(
            repo_root,
            python_command,
            pio_command or (),
            npm_command or "npm",
            project_config,
            skip_dashboard=skip_dashboard,
        )
        plan_by_id = {item["id"]: item for item in plan}

        if not failure_seen:
            for item in plan:
                check_id = item["id"]
                check = checks[check_id]
                if item.get("skipped"):
                    continue
                if check_id.startswith("pio_dependency_inventory_") and pio_command is None:
                    _record_failed_check(
                        output_dir,
                        check,
                        "PlatformIO was not found. Install/configure PlatformIO CLI or pass --pio with its launcher path.",
                    )
                    failure_seen = True
                    break
                if check_id == "firmware_native_tests" and pio_command is None:
                    _record_failed_check(
                        output_dir,
                        check,
                        "PlatformIO was not found. Install/configure PlatformIO CLI or pass --pio with its launcher path.",
                    )
                    failure_seen = True
                    break
                if check_id.startswith("dashboard_"):
                    if npm_command is None:
                        _record_failed_check(
                            output_dir,
                            check,
                            "Dashboard check unavailable: npm was not found on PATH. Install Node.js/npm, then rerun.",
                        )
                        failure_seen = True
                        break
                    dashboard_modules = repo_root / DASHBOARD_ROOT / "node_modules"
                    if not dashboard_modules.is_dir():
                        _record_failed_check(
                            output_dir,
                            check,
                            "Dashboard dependencies are missing. Run `npm ci` manually in dashboard/ and rerun; this tool never installs dependencies.",
                        )
                        failure_seen = True
                        break
                if check_id.startswith("firmware_") and check_id not in plan_by_id:
                    continue
                if check_id.startswith("firmware_build_") and pio_command is None:
                    _record_failed_check(
                        output_dir,
                        check,
                        "PlatformIO was not found. Install/configure PlatformIO CLI or pass --pio with its launcher path.",
                    )
                    failure_seen = True
                    break

                command = item["command"]
                check["command"] = list(command)
                start = clock()
                try:
                    result = run(command, item["cwd"], item["environment"])
                    stdout = _result_text(getattr(result, "stdout", ""))
                    stderr = _result_text(getattr(result, "stderr", ""))
                    exit_code = int(getattr(result, "returncode", 1))
                except Exception as error:  # retain a useful partial manifest for launch errors
                    stdout = ""
                    stderr = f"Command launch failed: {type(error).__name__}: {error}"
                    exit_code = 1
                duration = max(0.0, clock() - start)
                check["duration_seconds"] = round(duration, 3)
                check["exit_code"] = exit_code
                check["log"] = _write_check_log(output_dir, check_id, stdout, stderr)
                if exit_code != 0:
                    check.update(
                        status="failed",
                        message=_command_failure_message(check_id, command, exit_code, stderr),
                    )
                    failure_seen = True
                    break

                pio_environment = item.get("pio_environment")
                if pio_environment:
                    try:
                        requirements, required_packages, _libraries = _pio_package_requirements(
                            repo_root, pio_environment, platformio_core_dir
                        )
                        inventory = _parse_pio_package_inventory(stdout + "\n" + stderr)
                        present_packages = set(inventory["installed_packages"])
                        if inventory["platform"]:
                            present_packages.add(inventory["platform"]["name"])
                        missing_packages = sorted(required_packages - present_packages)
                        if inventory["platform"] is None:
                            missing_packages.append(requirements["platform"]["name"])
                        elif inventory["platform"]["name"] != requirements["platform"]["name"]:
                            missing_packages.append(requirements["platform"]["name"])
                        elif inventory["platform"]["version"] != requirements["platform"]["version"]:
                            missing_packages.append(
                                f"{requirements['platform']['name']}@{requirements['platform']['version']}"
                            )
                        if missing_packages:
                            missing = sorted(set(missing_packages))
                            check.update(
                                status="failed",
                                message=(
                                    "Required PlatformIO packages are missing or mismatched: "
                                    + ", ".join(missing)
                                    + ". Install them manually, then rerun; the preflight never installs packages."
                                ),
                            )
                            log_path = output_dir / check["log"]
                            with log_path.open("a", encoding="utf-8") as log:
                                log.write("\n=== PREFLIGHT VALIDATION ===\n" + check["message"] + "\n")
                            failure_seen = True
                            break
                        manifest["platformio_packages"][pio_environment] = {
                            **requirements,
                            **inventory,
                            "status": "available",
                        }
                        check.update(status="passed", message="Required PlatformIO packages are already available; no installation was attempted.")
                    except Exception as error:
                        check.update(
                            status="failed",
                            message=f"Could not verify PlatformIO packages: {type(error).__name__}: {error}",
                        )
                        log_path = output_dir / check["log"]
                        with log_path.open("a", encoding="utf-8") as log:
                            log.write("\n=== PREFLIGHT VALIDATION ===\n" + check["message"] + "\n")
                        failure_seen = True
                        break
                    continue

                passing_tests = _passing_test_count(check_id, stdout + "\n" + stderr)
                if check_id in {
                    "firmware_native_tests",
                    "vehicle_lidar_pytests",
                    "firmware_metadata_pytests",
                    "dashboard_tests",
                }:
                    if passing_tests < 1:
                        check.update(
                            status="failed",
                            message="Command returned success but reported no passing tests; refusing a false green.",
                        )
                        failure_seen = True
                        break
                    check["tests_passed"] = passing_tests
                check.update(status="passed", message="Command completed successfully.")

                environment = item.get("firmware_environment")
                if environment:
                    identity_check = checks[f"firmware_identity_{environment}"]
                    identity_start = clock()
                    try:
                        metadata = generator.collect_metadata(repo_root, environment)
                        expected = _expected_identity(source_state, environment, metadata)
                        manifest["expected_hello_identity"][environment] = expected
                        manifest["artifacts"][environment] = _validate_and_copy_artifacts(
                            repo_root,
                            build_dir,
                            output_dir,
                            environment,
                            source_state,
                            generator,
                        )
                        identity_check.update(
                            status="passed",
                            exit_code=0,
                            duration_seconds=round(max(0.0, clock() - identity_start), 3),
                            message="Generated metadata and loadable firmware boot identity match the captured source.",
                        )
                        identity_check["log"] = _write_check_log(
                            output_dir,
                            identity_check["id"],
                            json.dumps(
                                {
                                    "expected": expected,
                                    "artifacts": manifest["artifacts"][environment],
                                },
                                indent=2,
                                sort_keys=True,
                            ),
                            "",
                        )
                    except Exception as error:
                        identity_check.update(
                            status="failed",
                            exit_code=1,
                            duration_seconds=round(max(0.0, clock() - identity_start), 3),
                            message=f"Artifact integrity failed: {type(error).__name__}: {error}",
                        )
                        identity_check["log"] = _write_check_log(
                            output_dir,
                            identity_check["id"],
                            "",
                            identity_check["message"],
                        )
                        failure_seen = True
                        break

        for check in checks.values():
            if check["status"] == "pending":
                check.update(status="not_run", message="Not run because an earlier required check failed.")

        try:
            final_state = _capture_source_state(repo_root, generator)
            manifest["source"]["final"] = {
                "source_revision": final_state["source_revision"],
                "source_dirty": final_state["source_dirty"],
                "source_dirty_known": final_state["source_dirty_known"],
                "fingerprints": final_state["fingerprints"],
            }
            start_identity = {
                key: source_state[key]
                for key in ("source_revision", "source_dirty", "source_dirty_known", "firmware_control_revision", "fingerprints")
            }
            final_identity = {
                key: final_state[key]
                for key in ("source_revision", "source_dirty", "source_dirty_known", "firmware_control_revision", "fingerprints")
            }
            if final_identity != start_identity:
                checks["source_integrity_final"].update(
                    status="failed",
                    exit_code=1,
                    message="Git HEAD, production dirty state, control revision, or source fingerprint changed during the run.",
                )
                failure_seen = True
            else:
                checks["source_integrity_final"].update(
                    status="passed",
                    exit_code=0,
                    message="Git HEAD and all production-source fingerprints remained stable during the run.",
                )
            checks["source_integrity_final"]["log"] = _write_check_log(
                output_dir,
                "source_integrity_final",
                json.dumps({"start": start_identity, "final": final_identity}, indent=2, sort_keys=True),
                "",
            )
        except Exception as error:
            checks["source_integrity_final"].update(
                status="failed",
                exit_code=1,
                message=f"Could not verify final source state: {type(error).__name__}: {error}",
            )
            checks["source_integrity_final"]["log"] = _write_check_log(
                output_dir, "source_integrity_final", "", checks["source_integrity_final"]["message"]
            )
            failure_seen = True
    except Exception as error:
        manifest["errors"].append(f"Preflight setup failed: {type(error).__name__}: {error}")
        for check in checks.values():
            if check["status"] == "pending":
                check.update(status="not_run", message="Not run because preflight setup failed.")
        failure_seen = True
        _write_check_log(output_dir, "preflight_setup", "", manifest["errors"][-1])

    _append_check_results(output_dir, checks)
    manifest["checks"] = list(checks.values())
    manifest["offline_ready"] = not failure_seen and _all_required_passed(manifest)
    manifest["hardware_verified"] = False
    _save_manifest(output_dir, manifest)
    return (0 if manifest["offline_ready"] else 1, output_dir / "manifest.json")


def _result_text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return str(value)


def _passing_test_count(check_id: str, output: str) -> int:
    """Extract a positive test count from known runner summaries."""

    if check_id == "firmware_native_tests":
        counts = [int(value) for value in re.findall(r"\[\s*PASSED\s*\]\s*(\d+)\s+tests?\b", output, re.I)]
        counts.extend(
            int(value)
            for value in re.findall(r"(\d+)\s+test cases?:\s*\d+\s+succeeded\b", output, re.I)
        )
        if counts:
            return max(counts)
        return len(re.findall(r"\[PASSED\]", output, re.I))
    matches = [int(value) for value in re.findall(r"\b(\d+)\s+passed\b", output, re.I)]
    return max(matches, default=0)


def _record_failed_check(output_dir: Path, check: dict[str, Any], message: str) -> None:
    check.update(status="failed", exit_code=1, duration_seconds=0.0, message=message)
    check["log"] = _write_check_log(output_dir, check["id"], "", message)


def _command_failure_message(
    check_id: str, command: Sequence[str], exit_code: int, stderr: str
) -> str:
    detail = f"Command exited with status {exit_code}; inspect the check log."
    if check_id.startswith("pio_dependency_inventory_"):
        return (
            "Could not read the installed PlatformIO package inventory. Confirm the selected "
            "PlatformIO launcher and its local package cache; the preflight never installs packages. "
            + detail
        )
    if check_id in {"vehicle_lidar_pytests", "firmware_metadata_pytests"}:
        if "No module named pytest" in stderr:
            return (
                f"pytest is missing from {command[0]!r}. Install the test dependency manually in that "
                "Python environment, then rerun; the preflight never installs Python packages."
            )
        if "Command launch failed" in stderr:
            return (
                f"Could not start Python launcher {command[0]!r}. Pass --python with an available "
                "interpreter containing pytest."
            )
        return "Python tests failed; inspect the check log and address the reported test or dependency error. " + detail
    if check_id.startswith("dashboard_"):
        return (
            "Dashboard command failed. Inspect the check log; if dependencies are missing, install them "
            "manually with npm ci in dashboard/. The preflight never installs npm packages. "
            + detail
        )
    if check_id.startswith("firmware_"):
        return (
            "PlatformIO command failed. Inspect the check log, resolve the reported build/test issue, "
            "and install any missing dependencies manually; the preflight never installs packages or "
            "uploads firmware. "
            + detail
        )
    return detail


def _run_command(
    command: Sequence[str], cwd: Path, environment: dict[str, str] | None
) -> Any:
    import subprocess

    return subprocess.run(
        list(command),
        cwd=str(cwd),
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
        shell=False,
        check=False,
    )


def _resolve_pio(python_command: str, explicit: str | None) -> list[str] | None:
    if explicit:
        return [explicit]
    for executable in ("pio", "platformio"):
        resolved = shutil.which(executable)
        if resolved:
            return [resolved]
    user_platformio = Path.home() / ".platformio" / "penv"
    candidates = (
        user_platformio / "Scripts" / "platformio.exe",
        user_platformio / "bin" / "platformio",
    )
    for candidate in candidates:
        if candidate.is_file():
            return [str(candidate)]
    try:
        if importlib.util.find_spec("platformio") is not None and Path(python_command).resolve() == Path(sys.executable).resolve():
            return [python_command, "-m", "platformio"]
    except (OSError, ValueError):
        pass
    return None


def _resolve_npm() -> str | None:
    name = "npm.cmd" if os.name == "nt" else "npm"
    return shutil.which(name)


def _parse_arguments(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python", help="Python launcher used for pytest (defaults to this interpreter).")
    parser.add_argument("--pio", help="PlatformIO launcher path or command (defaults to PATH/installed PlatformIO).")
    parser.add_argument(
        "--build-dir",
        type=Path,
        help="Persistent PlatformIO build cache (default: logs/firmware-preflight/build).",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Parent directory for this run's unique manifest, logs, and artifacts.",
    )
    parser.add_argument(
        "--skip-dashboard",
        action="store_true",
        help="Explicitly skip dashboard test/lint/build; manifest will not be offline-ready.",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_arguments(argv)
    root = repository_root()
    python_command = args.python or sys.executable
    pio_command = _resolve_pio(python_command, args.pio)
    npm_command = _resolve_npm()
    default_output = root / "logs/firmware-preflight/runs"
    build_dir = args.build_dir or (root / "logs/firmware-preflight/build")
    output_parent = args.output_dir or default_output
    code, manifest_path = run_preflight(
        root,
        python_command=python_command,
        pio_command=pio_command,
        npm_command=npm_command,
        build_dir=build_dir,
        output_parent=output_parent,
        skip_dashboard=args.skip_dashboard,
    )
    print(f"Firmware offline preflight manifest: {manifest_path}")
    print(f"Offline ready: {json.loads(manifest_path.read_text(encoding='utf-8'))['offline_ready']}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
