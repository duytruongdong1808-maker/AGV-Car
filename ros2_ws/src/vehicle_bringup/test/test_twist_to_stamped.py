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

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


def _repository_root() -> Path | None:
    test_path = Path(__file__).resolve()
    for candidate in (test_path, *test_path.parents):
        if (candidate / 'ros2_ws' / 'src').is_dir():
            return candidate
    return None


def _adapter_script() -> Path | None:
    repository_root = _repository_root()
    if repository_root is not None:
        source_path = (
            repository_root
            / 'ros2_ws'
            / 'src'
            / 'vehicle_bringup'
            / 'scripts'
            / 'twist_to_stamped.py'
        )
        if source_path.is_file():
            return source_path

    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_prefix,
        )
    except ImportError:
        return None

    try:
        installed_path = (
            Path(get_package_prefix('vehicle_bringup'))
            / 'lib'
            / 'vehicle_bringup'
            / 'twist_to_stamped.py'
        )
    except PackageNotFoundError:
        return None
    return installed_path if installed_path.is_file() else None


def _load_adapter_module():
    path = _adapter_script()
    if path is None:
        pytest.skip('vehicle_bringup adapter script is not available')
    spec = importlib.util.spec_from_file_location('twist_to_stamped', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load adapter module from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def adapter_module():
    pytest.importorskip('rclpy')
    pytest.importorskip('geometry_msgs.msg')
    pytest.importorskip('builtin_interfaces.msg')
    return _load_adapter_module()


class _DeterministicClock:
    def __init__(self, stamps: list[tuple[int, int]]):
        self._stamps = iter(stamps)

    def now(self):
        from builtin_interfaces.msg import Time

        sec, nanosec = next(self._stamps)
        stamp = Time()
        stamp.sec = sec
        stamp.nanosec = nanosec
        return SimpleNamespace(to_msg=lambda: stamp)


class _PublisherDouble:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _adapter_double(clock, publisher):
    return SimpleNamespace(
        get_clock=lambda: clock,
        publisher=publisher,
    )


def test_callback_publishes_twist_stamped_with_input_content_and_stamp(
    adapter_module,
):
    from geometry_msgs.msg import Twist, TwistStamped

    input_twist = Twist()
    input_twist.linear.x = 0.25
    input_twist.linear.y = -0.50
    input_twist.linear.z = 0.75
    input_twist.angular.x = -1.0
    input_twist.angular.y = 1.25
    input_twist.angular.z = -1.50
    publisher = _PublisherDouble()
    adapter = _adapter_double(
        _DeterministicClock([(123, 456)]),
        publisher,
    )

    adapter_module.TwistToStampedAdapter.callback(adapter, input_twist)

    assert len(publisher.messages) == 1
    output = publisher.messages[0]
    assert isinstance(output, TwistStamped)
    assert output.twist.linear.x == pytest.approx(0.25)
    assert output.twist.linear.y == pytest.approx(-0.50)
    assert output.twist.linear.z == pytest.approx(0.75)
    assert output.twist.angular.x == pytest.approx(-1.0)
    assert output.twist.angular.y == pytest.approx(1.25)
    assert output.twist.angular.z == pytest.approx(-1.50)
    assert output.header.stamp.sec == 123
    assert output.header.stamp.nanosec == 456
    assert output.header.stamp.sec != 0 or output.header.stamp.nanosec != 0


def test_callback_uses_a_fresh_clock_stamp_for_each_input(adapter_module):
    from geometry_msgs.msg import Twist

    first = Twist()
    first.linear.x = 0.1
    second = Twist()
    second.linear.x = -0.2
    publisher = _PublisherDouble()
    adapter = _adapter_double(
        _DeterministicClock([(7, 11), (8, 13)]),
        publisher,
    )

    adapter_module.TwistToStampedAdapter.callback(adapter, first)
    adapter_module.TwistToStampedAdapter.callback(adapter, second)

    assert len(publisher.messages) == 2
    first_output, second_output = publisher.messages
    assert first_output is not second_output
    assert first_output.twist.linear.x == pytest.approx(0.1)
    assert second_output.twist.linear.x == pytest.approx(-0.2)
    assert (
        first_output.header.stamp.sec,
        first_output.header.stamp.nanosec,
    ) == (7, 11)
    assert (
        second_output.header.stamp.sec,
        second_output.header.stamp.nanosec,
    ) == (8, 13)
