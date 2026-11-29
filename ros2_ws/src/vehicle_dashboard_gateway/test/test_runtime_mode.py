"""Regression tests for serialized runtime topology replacement."""

import signal
import subprocess

import pytest

from vehicle_dashboard_gateway.runtime_mode import (
    RuntimeModeSupervisor,
    build_runtime_topology_command,
)


class FakeProcess:
    def __init__(self, pid):
        self.pid = pid
        self.returncode = None
        self.wait_calls = []

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.wait_calls.append(timeout)
        if self.returncode is None:
            raise subprocess.TimeoutExpired('ros2 launch', timeout)
        return self.returncode


def test_mapping_command_uses_slam_topology_without_localization_map():
    command = build_runtime_topology_command(
        mode='mapping',
        sim=True,
        use_sim_time=True,
        real_robot=False,
        explore=True,
        readiness_timeout=45.0,
        nav_motion_model='Omni',
    )

    assert command == [
        'ros2', 'launch', 'vehicle_bringup', 'runtime_topology.launch.py',
        'mode:=mapping', 'sim:=true', 'use_sim_time:=true',
        'real_robot:=false', 'explore:=true', 'readiness_timeout:=45.0',
        'nav_motion_model:=Omni', 'map:=', 'initial_pose_x:=0.0',
        'initial_pose_y:=0.0', 'initial_pose_yaw:=0.0',
    ]


def test_localization_command_requires_selected_map_and_finite_pose():
    command = build_runtime_topology_command(
        mode='localization',
        sim=False,
        use_sim_time=False,
        real_robot=True,
        map_path='/maps/warehouse.yaml',
        initial_pose=(1.25, -0.5, 0.75),
        readiness_timeout=60.0,
        nav_motion_model='default',
    )

    assert 'mode:=localization' in command
    assert 'map:=/maps/warehouse.yaml' in command
    assert 'initial_pose_x:=1.25' in command
    assert 'initial_pose_y:=-0.5' in command
    assert 'initial_pose_yaw:=0.75' in command
    assert 'explore:=false' in command


@pytest.mark.parametrize('kwargs', [
    {'mode': 'localization'},
    {'mode': 'localization', 'map_path': '/maps/room.yaml', 'initial_pose': (0, 0, float('nan'))},
    {'mode': 'other'},
])
def test_invalid_topology_request_is_rejected(kwargs):
    with pytest.raises(ValueError):
        build_runtime_topology_command(
            sim=True,
            use_sim_time=True,
            real_robot=False,
            readiness_timeout=60.0,
            nav_motion_model='default',
            **kwargs,
        )


def test_switch_stops_old_process_group_before_starting_new_topology():
    events = []
    processes = []

    def process_factory(command, **kwargs):
        events.append(('start', command[4]))
        process = FakeProcess(len(processes) + 1)
        processes.append(process)
        return process

    def signal_group(pid, signum):
        events.append(('signal', pid, signum))
        processes[pid - 1].returncode = 0

    manager = RuntimeModeSupervisor(
        sim=True,
        use_sim_time=True,
        real_robot=False,
        process_factory=process_factory,
        signal_process_group=signal_group,
        stop_timeout=0.1,
    )

    manager.start('mapping')
    manager.mark_ready('mapping')
    manager.switch(
        'localization', map_path='/maps/room.yaml', initial_pose=(1.0, 2.0, 0.5),
    )

    assert events == [
        ('start', 'mode:=mapping'),
        ('signal', 1, signal.SIGINT),
        ('start', 'mode:=localization'),
    ]
    assert manager.snapshot() == {
        'state': 'starting', 'mode': 'localization', 'reason': None,
    }


def test_failed_stop_keeps_new_topology_from_starting():
    starts = []

    def process_factory(command, **kwargs):
        starts.append(command)
        return FakeProcess(len(starts))

    manager = RuntimeModeSupervisor(
        sim=True,
        use_sim_time=True,
        real_robot=False,
        process_factory=process_factory,
        signal_process_group=lambda _pid, _signal: None,
        stop_timeout=0.001,
    )
    manager.start('mapping')

    with pytest.raises(RuntimeError, match='did not stop'):
        manager.switch(
            'localization', map_path='/maps/room.yaml', initial_pose=(0.0, 0.0, 0.0),
        )

    assert len(starts) == 1
    assert manager.snapshot()['state'] == 'fault'


def test_unexpected_launch_exit_is_reported_as_fault():
    process = FakeProcess(1)
    manager = RuntimeModeSupervisor(
        sim=True,
        use_sim_time=True,
        real_robot=False,
        process_factory=lambda *_args, **_kwargs: process,
        signal_process_group=lambda *_args: None,
    )
    manager.start('mapping')
    process.returncode = 1

    assert manager.snapshot() == {
        'state': 'fault', 'mode': 'mapping', 'reason': 'runtime topology exited with code 1',
    }


def test_child_exit_cannot_be_marked_ready():
    process = FakeProcess(1)
    manager = RuntimeModeSupervisor(
        sim=True,
        use_sim_time=True,
        real_robot=False,
        process_factory=lambda *_args, **_kwargs: process,
        signal_process_group=lambda *_args: None,
    )
    manager.start('mapping')
    process.returncode = 2

    assert not manager.mark_ready('mapping')
    assert manager.snapshot()['state'] == 'fault'
