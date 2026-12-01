"""Replace mutually exclusive Mapping and Localization ROS topologies."""

from __future__ import annotations

import math
import os
import signal
import subprocess
import threading
from typing import Callable, Sequence


def build_runtime_topology_command(
    *,
    mode: str,
    sim: bool,
    use_sim_time: bool,
    real_robot: bool,
    readiness_timeout: float,
    nav_motion_model: str,
    explore: bool = False,
    map_path: str = '',
    initial_pose: Sequence[float] | None = None,
) -> list[str]:
    """Build a shell-free ROS launch command for a validated target mode."""
    if mode not in {'mapping', 'localization'}:
        raise ValueError('runtime mode must be mapping or localization')
    if not all(type(value) is bool for value in (sim, use_sim_time, real_robot, explore)):
        raise ValueError('runtime topology flags must be boolean')
    if not math.isfinite(readiness_timeout) or readiness_timeout <= 0.0:
        raise ValueError('runtime topology readiness timeout must be positive and finite')
    if nav_motion_model not in {'default', 'Omni', 'DiffDrive'}:
        raise ValueError('unsupported Nav2 motion model')
    if explore and mode != 'mapping':
        raise ValueError('autonomous mapping is available only in Mapping mode')

    pose = (0.0, 0.0, 0.0) if initial_pose is None else tuple(initial_pose)
    if len(pose) != 3 or any(
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        for value in pose
    ):
        raise ValueError('initial pose must contain three finite numbers')
    if mode == 'localization' and (not map_path or not map_path.strip()):
        raise ValueError('Localization mode requires a saved map YAML path')
    if mode == 'localization' and not -math.pi <= pose[2] <= math.pi:
        raise ValueError('initial pose yaw must be within [-pi, pi]')

    args = [
        'ros2', 'launch', 'vehicle_bringup', 'runtime_topology.launch.py',
        f'mode:={mode}',
        f'sim:={str(sim).lower()}',
        f'use_sim_time:={str(use_sim_time).lower()}',
        f'real_robot:={str(real_robot).lower()}',
        f'explore:={str(explore and mode == "mapping").lower()}',
        f'readiness_timeout:={readiness_timeout}',
        f'nav_motion_model:={nav_motion_model}',
        f'map:={map_path if mode == "localization" else ""}',
        f'initial_pose_x:={float(pose[0])}',
        f'initial_pose_y:={float(pose[1])}',
        f'initial_pose_yaw:={float(pose[2])}',
    ]
    return args


class RuntimeModeSupervisor:
    """Ensure at most one mode topology process can own ``map -> odom``."""

    def __init__(
        self,
        *,
        sim: bool,
        use_sim_time: bool,
        real_robot: bool,
        explore: bool = False,
        readiness_timeout: float = 60.0,
        nav_motion_model: str = 'default',
        process_factory: Callable[..., subprocess.Popen] = subprocess.Popen,
        signal_process_group: Callable[[int, int], None] = os.killpg,
        stop_timeout: float = 10.0,
    ) -> None:
        if not math.isfinite(stop_timeout) or stop_timeout <= 0.0:
            raise ValueError('runtime topology stop timeout must be positive and finite')
        self._sim = sim
        self._use_sim_time = use_sim_time
        self._real_robot = real_robot
        self._explore = explore
        self._readiness_timeout = readiness_timeout
        self._nav_motion_model = nav_motion_model
        self._process_factory = process_factory
        self._signal_process_group = signal_process_group
        self._stop_timeout = stop_timeout
        self._lock = threading.Lock()
        self._transition_lock = threading.Lock()
        self._process: subprocess.Popen | None = None
        self._state = 'stopped'
        self._mode: str | None = None
        self._reason: str | None = None

    def start(
        self,
        mode: str,
        *,
        map_path: str = '',
        initial_pose: Sequence[float] | None = None,
    ) -> None:
        self._replace(mode, map_path=map_path, initial_pose=initial_pose)

    def switch(
        self,
        mode: str,
        *,
        map_path: str = '',
        initial_pose: Sequence[float] | None = None,
    ) -> None:
        self._replace(mode, map_path=map_path, initial_pose=initial_pose)

    def mark_ready(self, mode: str) -> bool:
        with self._lock:
            if self._state != 'starting' or self._mode != mode:
                return False
            process = self._process
            if process is None or process.poll() is not None:
                self._state = 'fault'
                code = None if process is None else process.returncode
                self._reason = f'runtime topology exited with code {code}'
                return False
            self._state = 'ready'
            self._reason = None
            return True

    def snapshot(self) -> dict[str, str | None]:
        with self._lock:
            process = self._process
            if (
                process is not None and self._state in {'starting', 'ready'}
                and process.poll() is not None
            ):
                self._state = 'fault'
                self._reason = f'runtime topology exited with code {process.returncode}'
            return {
                'state': self._state,
                'mode': self._mode,
                'reason': self._reason,
            }

    def stop(self) -> None:
        self._transition_lock.acquire()
        try:
            with self._lock:
                process = self._process
                self._state = 'stopping'
            if process is not None:
                self._stop_process(process)
            with self._lock:
                self._process = None
                self._state = 'stopped'
                self._mode = None
                self._reason = None
        except Exception as exc:
            with self._lock:
                self._state = 'fault'
                self._reason = str(exc)
            raise
        finally:
            self._transition_lock.release()

    def _replace(
        self,
        mode: str,
        *,
        map_path: str,
        initial_pose: Sequence[float] | None,
    ) -> None:
        command = build_runtime_topology_command(
            mode=mode,
            sim=self._sim,
            use_sim_time=self._use_sim_time,
            real_robot=self._real_robot,
            explore=self._explore,
            readiness_timeout=self._readiness_timeout,
            nav_motion_model=self._nav_motion_model,
            map_path=map_path,
            initial_pose=initial_pose,
        )
        if not self._transition_lock.acquire(blocking=False):
            raise RuntimeError('runtime topology transition is already in progress')
        try:
            with self._lock:
                old_process = self._process
                self._state = 'stopping' if old_process is not None else 'starting'
                self._reason = None
            if old_process is not None:
                self._stop_process(old_process)
            with self._lock:
                self._process = None
                self._mode = mode
                self._state = 'starting'
            process = self._process_factory(command, start_new_session=True)
            with self._lock:
                self._process = process
            if process.poll() is not None:
                raise RuntimeError(
                    f'runtime topology exited during startup with code {process.returncode}'
                )
        except Exception as exc:
            with self._lock:
                self._state = 'fault'
                self._reason = str(exc)
            raise
        finally:
            self._transition_lock.release()

    def _stop_process(self, process: subprocess.Popen) -> None:
        if process.poll() is not None:
            return
        try:
            self._signal_process_group(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=self._stop_timeout)
            return
        except subprocess.TimeoutExpired:
            pass
        try:
            self._signal_process_group(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=self._stop_timeout)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError('runtime topology process did not stop') from exc
