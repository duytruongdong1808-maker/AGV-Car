# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generate deterministic, per-environment firmware build identity."""

from __future__ import annotations

import hashlib
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any


SCONS_IMPORT = globals().get("Import")
CONTROL_REVISION = 3
FIRMWARE_VERSION = "orc-lds02rr-8"
PROTOCOL_VERSION = "lds02rr-usb.v1"
GENERATED_HEADER = "firmware_build_metadata.h"

_SOURCE_SUFFIXES = {
    ".c", ".cc", ".cpp", ".h", ".hpp", ".ino", ".json", ".py",
    ".properties", ".s", ".yaml", ".yml",
}
_EXCLUDED_COMPONENTS = {
    ".git", ".pio", "build", "docs", "example", "examples", "test", "tests",
    "__pycache__",
}
_ROBOT_CONFIG_INPUTS = (
    "config/robot/robot_params.yaml",
    "config/robot/robot_params_real.yaml",
)
_EXPLICIT_PRODUCTION_INPUTS = {
    "firmware/esp32_mecanum_controller/platformio.ini",
    "firmware/esp32_mecanum_controller/scripts/build/generate_robot_config.py",
    "firmware/esp32_mecanum_controller/scripts/build/generate_build_metadata.py",
    *_ROBOT_CONFIG_INPUTS,
}


def _relative_posix(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix()


def _is_production_input(relative_path: str) -> bool:
    """Return whether a repository path can affect the firmware image."""

    normalized = relative_path.replace("\\", "/")
    parts = tuple(part.lower() for part in normalized.split("/"))
    name = parts[-1]
    if (any("secret" in part or "credential" in part for part in parts) or
            name.startswith(".env")):
        return False
    if name.endswith((".pem", ".key", ".p12", ".pfx")):
        return False
    if normalized in _EXPLICIT_PRODUCTION_INPUTS:
        return True
    if any(part in _EXCLUDED_COMPONENTS for part in parts):
        return False

    firmware_prefix = "firmware/esp32_mecanum_controller/"
    if not normalized.startswith(firmware_prefix):
        return False
    remainder = normalized[len(firmware_prefix):]
    if not remainder.startswith(("src/", "include/", "lib/", "boards/", "variants/")):
        return False
    return Path(name).suffix.lower() in _SOURCE_SUFFIXES


def production_input_paths(repo_root: Path) -> list[Path]:
    """List existing firmware code/config/build inputs in stable path order."""

    repo_root = repo_root.resolve()
    firmware_root = repo_root / "firmware" / "esp32_mecanum_controller"
    candidates: set[Path] = set()

    for directory in ("src", "include", "lib", "boards", "variants"):
        root = firmware_root / directory
        if root.is_dir():
            candidates.update(path for path in root.rglob("*") if path.is_file())

    candidates.update(
        firmware_root / relative
        for relative in (
            "platformio.ini",
            "scripts/build/generate_robot_config.py",
            "scripts/build/generate_build_metadata.py",
        )
    )
    candidates.update(repo_root / path for path in _ROBOT_CONFIG_INPUTS)

    return sorted(
        (path for path in candidates if path.is_file() and _is_production_input(
            _relative_posix(path, repo_root)
        )),
        key=lambda path: _relative_posix(path, repo_root),
    )


def source_fingerprint(repo_root: Path, build_environment: str) -> str:
    """Hash production inputs and the selected image environment, without time."""

    digest = hashlib.sha256()
    digest.update(b"orc-firmware-source-fingerprint-v1\0")
    environment = normalize_build_environment(build_environment).encode("utf-8")
    digest.update(len(environment).to_bytes(8, "big"))
    digest.update(environment)

    for path in production_input_paths(repo_root):
        relative = _relative_posix(path, repo_root).encode("utf-8")
        content = path.read_bytes()
        digest.update(len(relative).to_bytes(8, "big"))
        digest.update(relative)
        digest.update(len(content).to_bytes(8, "big"))
        digest.update(content)
    return "sha256:" + digest.hexdigest()


def normalize_build_environment(value: str) -> str:
    """Keep the compiled JSON identity value safe and bounded."""

    candidate = str(value)
    if re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", candidate):
        return candidate
    return "unknown"


def _git_source_state(repo_root: Path) -> tuple[str, bool, bool]:
    """Return revision, relevant-input dirty state, and whether dirty is known."""

    try:
        revision_result = subprocess.run(
            ["git", "rev-parse", "--verify", "HEAD"],
            cwd=repo_root,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        revision = revision_result.stdout.decode("ascii", errors="strict").strip()
        if (revision_result.returncode != 0 or
                re.fullmatch(r"[0-9a-fA-F]{40,64}", revision) is None):
            return "unknown", False, False

        status_result = subprocess.run(
            ["git", "status", "--porcelain=v1", "-z", "--untracked-files=all"],
            cwd=repo_root,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            check=False,
        )
    except (OSError, UnicodeDecodeError, subprocess.SubprocessError):
        return "unknown", False, False

    if status_result.returncode != 0:
        return revision, False, False

    fields = status_result.stdout.split(b"\0")
    dirty = False
    index = 0
    while index < len(fields):
        field = fields[index]
        index += 1
        if not field:
            continue
        record = os.fsdecode(field)
        if len(record) < 4:
            continue
        status = record[:2]
        path = record[3:]
        if _is_production_input(path):
            dirty = True
            break
        if "R" in status or "C" in status:
            # Porcelain -z writes the original path as the following token.
            if index < len(fields):
                original = os.fsdecode(fields[index])
                index += 1
                if _is_production_input(original):
                    dirty = True
                    break
    return revision, dirty, True


def collect_metadata(repo_root: Path, build_environment: str) -> dict[str, Any]:
    """Collect reproducible source/build identity for one PlatformIO env."""

    build_environment = normalize_build_environment(build_environment)
    revision, dirty, dirty_known = _git_source_state(repo_root.resolve())
    return {
        "protocol": PROTOCOL_VERSION,
        "firmware": FIRMWARE_VERSION,
        "firmware_control_revision": CONTROL_REVISION,
        "source_revision": revision,
        "source_dirty": dirty,
        "source_dirty_known": dirty_known,
        "build_environment": build_environment,
        "source_fingerprint": source_fingerprint(repo_root, build_environment),
    }


def _cpp_string(value: str) -> str:
    """Render known ASCII identity values as safe C++ string literals."""

    # All fields are git hex, fixed protocol labels, a SHA-256 value, or a
    # PlatformIO environment name. Escape anyway so unusual names stay safe.
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    escaped = escaped.replace("\n", "\\n").replace("\r", "\\r")
    return f'"{escaped}"'


def render_header(metadata: dict[str, Any]) -> str:
    """Render the generated per-environment C++ metadata header."""

    dirty = "true" if metadata["source_dirty"] else "false"
    dirty_known = "true" if metadata["source_dirty_known"] else "false"
    return f'''#pragma once

namespace firmware_build {{
inline constexpr int kControlRevision = {CONTROL_REVISION};
inline constexpr char kProtocol[] = {_cpp_string(metadata["protocol"])};
inline constexpr char kFirmware[] = {_cpp_string(metadata["firmware"])};
inline constexpr char kSourceRevision[] = {_cpp_string(metadata["source_revision"])};
inline constexpr bool kSourceDirty = {dirty};
inline constexpr bool kSourceDirtyKnown = {dirty_known};
inline constexpr char kBuildEnvironment[] = {_cpp_string(metadata["build_environment"])};
inline constexpr char kSourceFingerprint[] = {_cpp_string(metadata["source_fingerprint"])};
}}  // namespace firmware_build
'''


def generate(repo_root: Path, build_directory: Path, build_environment: str) -> dict[str, Any]:
    """Write metadata under this environment's BUILD_DIR and return its values."""

    metadata = collect_metadata(repo_root, build_environment)
    output = build_directory / GENERATED_HEADER
    output.parent.mkdir(parents=True, exist_ok=True)
    content = render_header(metadata)
    if not output.exists() or output.read_text(encoding="utf-8") != content:
        output.write_text(content, encoding="utf-8", newline="\n")
    return metadata


def _platformio_pre_script() -> None:
    SCONS_IMPORT("env")
    platformio_env = globals()["env"]
    firmware_root = Path(platformio_env.subst("$PROJECT_DIR")).resolve()
    repo_root = firmware_root.parents[1]
    build_directory = Path(platformio_env.subst("$BUILD_DIR")).resolve()
    build_environment = str(platformio_env.get("PIOENV", "unknown"))
    metadata = generate(repo_root, build_directory, build_environment)
    platformio_env.Append(CPPPATH=[str(build_directory)])
    print(
        "[build_identity] "
        f"env={build_environment} revision={metadata['source_revision']} "
        f"dirty={metadata['source_dirty']} "
        f"dirty_known={metadata['source_dirty_known']} "
        f"fingerprint={metadata['source_fingerprint']}"
    )


if SCONS_IMPORT is not None:
    _platformio_pre_script()
