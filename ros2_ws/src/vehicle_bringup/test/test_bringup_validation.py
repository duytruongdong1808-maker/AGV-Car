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

import pytest


def _repository_root() -> Path | None:
    test_path = Path(__file__).resolve()
    for candidate in (test_path, *test_path.parents):
        if (candidate / 'ros2_ws' / 'src').is_dir():
            return candidate
    return None


def _package_file(package: str, relative_path: str) -> Path | None:
    repository_root = _repository_root()
    if repository_root is not None:
        source_path = (
            repository_root / 'ros2_ws' / 'src' / package / relative_path
        )
        if source_path.is_file():
            return source_path

    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_share_directory,
        )
    except ImportError:
        return None

    try:
        installed_path = (
            Path(get_package_share_directory(package)) / relative_path
        )
    except PackageNotFoundError:
        return None
    return installed_path if installed_path.is_file() else None


def _load_bringup_module():
    path = _package_file('vehicle_bringup', 'launch/bringup.launch.py')
    if path is None:
        pytest.skip('vehicle_bringup launch file is not available')
    spec = importlib.util.spec_from_file_location('vehicle_bringup_launch', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load launch module from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def bringup_module():
    pytest.importorskip('ament_index_python.packages')
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    return _load_bringup_module()


def _launch_context(
    *,
    sim: str = 'true',
    nav2: str = 'true',
    slam: str = 'true',
    explore: str = 'false',
    map_value: str = '',
    readiness_timeout: str = '60.0',
):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'sim': sim,
        'nav2': nav2,
        'slam': slam,
        'explore': explore,
        'map': map_value,
        'readiness_timeout': readiness_timeout,
    })
    return context


@pytest.mark.parametrize(
    (
        'case_name',
        'nav2',
        'slam',
        'readiness_timeout',
        'map_content',
        'expected_message',
    ),
    [
        (
            'missing map YAML',
            'true',
            'false',
            '60.0',
            None,
            'map YAML does not exist',
        ),
        (
            'missing image entry',
            'true',
            'false',
            '60.0',
            'resolution: 0.05\norigin: [0, 0, 0]\n',
            'has no image entry',
        ),
        (
            'missing image file',
            'true',
            'false',
            '60.0',
            'image: missing.pgm\nresolution: 0.05\n',
            'map image does not exist',
        ),
        (
            'package image URI',
            'true',
            'false',
            '60.0',
            'image: package://vehicle_navigation/maps/demo_map.pgm\n',
            'must be a local relative or absolute path',
        ),
        (
            'negative readiness timeout',
            'true',
            'true',
            '-0.1',
            None,
            'positive number',
        ),
        (
            'invalid nav2 value',
            'maybe',
            'true',
            '60.0',
            None,
            "nav2 must be 'true' or 'false'",
        ),
        (
            'invalid slam value',
            'true',
            'maybe',
            '60.0',
            None,
            "slam must be 'true' or 'false'",
        ),
    ],
    ids=[
        'missing_map_yaml',
        'missing_image_entry',
        'missing_image_file',
        'package_image_uri',
        'negative_readiness_timeout',
        'invalid_nav2_value',
        'invalid_slam_value',
    ],
)
def test_validate_mode_rejects_invalid_configuration(
    tmp_path,
    bringup_module,
    case_name,
    nav2,
    slam,
    readiness_timeout,
    map_content,
    expected_message,
):
    map_path = tmp_path / f'{case_name.replace(" ", "_")}.yaml'
    if map_content is not None:
        map_path.write_text(map_content, encoding='utf-8')

    context = _launch_context(
        nav2=nav2,
        slam=slam,
        map_value=str(map_path),
        readiness_timeout=readiness_timeout,
    )
    with pytest.raises(RuntimeError, match=expected_message):
        bringup_module._validate_mode(context)


def test_validate_mode_requires_map_for_localization(bringup_module):
    context = _launch_context(nav2='true', slam='false', map_value='')

    with pytest.raises(RuntimeError, match='requires map'):
        bringup_module._validate_mode(context)


def test_validate_mode_allows_mapping_without_map(bringup_module):
    context = _launch_context(nav2='true', slam='true')

    assert bringup_module._validate_mode(context) == []


def test_bringup_forwards_explore_flag_to_navigation(bringup_module):
    from types import SimpleNamespace

    from launch import LaunchContext
    from launch.actions import RegisterEventHandler

    description = bringup_module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations['explore'] = 'true'
    handler_action = next(
        action for action in description.entities if isinstance(action, RegisterEventHandler)
    )
    callback = handler_action.event_handler._OnActionEventBase__on_event
    include, = callback(SimpleNamespace(returncode=0), context)
    arguments = dict(include.launch_arguments)

    assert arguments['explore'].perform(context) == 'true'


def test_validate_mode_allows_localization_with_existing_map_and_image(
    tmp_path,
    bringup_module,
):
    image_path = tmp_path / 'map.pgm'
    image_path.write_bytes(b'P5\n1 1\n255\n\x00')
    map_path = tmp_path / 'map.yaml'
    map_path.write_text(
        'image: map.pgm\nresolution: 0.05\n',
        encoding='utf-8',
    )
    context = _launch_context(
        nav2='true',
        slam='false',
        map_value=str(map_path),
    )

    assert bringup_module._validate_mode(context) == []


@pytest.mark.parametrize(
    ('overrides', 'expected_message'),
    [
        ({'nav2': 'false'}, 'explore:=true requires nav2:=true'),
        ({'slam': 'false', 'map_value': 'unused.yaml'}, 'explore:=true requires slam:=true'),
        ({'sim': 'false'}, 'explore:=true requires sim:=true'),
    ],
)
def test_validate_mode_restricts_exploration_to_simulation_mapping(
    bringup_module, overrides, expected_message,
):
    context_values = {'explore': 'true', **overrides}
    context = _launch_context(**context_values)

    with pytest.raises(RuntimeError, match=expected_message):
        bringup_module._validate_mode(context)


@pytest.mark.parametrize(
    ('overrides', 'error'),
    [
        ({'sim': 'false'}, 'requires simulated live SLAM'),
        ({'nav2': 'false'}, 'requires simulated live SLAM'),
        ({'slam': 'false'}, 'requires simulated live SLAM'),
        ({'explore': 'true'}, 'requires simulated live SLAM'),
        ({'fixed_path': 'maybe'}, 'fixed_path must be'),
        ({}, None),
    ],
)
def test_fixed_path_requires_simulated_live_slam(bringup_module, overrides, error):
    values = dict(overrides)
    fixed_path = values.pop('fixed_path', 'true')
    context = _launch_context(**values)
    context.launch_configurations['fixed_path'] = fixed_path
    if error:
        with pytest.raises(RuntimeError, match=error):
            bringup_module._validate_mode(context)
    else:
        assert bringup_module._validate_mode(context) == []
