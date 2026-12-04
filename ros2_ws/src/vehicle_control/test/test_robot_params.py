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

yaml = pytest.importorskip('yaml')


EXPECTED_PARAMS = {
    'wheel_radius': 0.030,
    'wheel_width': 0.040,
    'wheel_base_x': 0.085,
    'wheel_base_y': 0.120,
    'chassis_length': 0.225,
    'chassis_width': 0.160,
    'chassis_height': 0.024,
    'chassis_center_z': 0.035,
    'conveyor_length': 0.500,
    'conveyor_width': 0.245,
    'conveyor_height': 0.084,
    'conveyor_offset_x': 0.023,
    'conveyor_offset_z': 0.130,
    'conveyor_support_height': 0.152,
    'footprint_half_length': 0.273,
    'footprint_half_width': 0.161,
    'lidar_offset_x': 0.190,
    'lidar_offset_y': 0.0,
    'lidar_offset_z': 0.0655,
    'lidar_offset_yaw': 0.0,
    'mass_base_link': 1.0,
    'mass_wheel_link': 0.06,
    'mass_lidar_link': 0.19,
    'mass_conveyor_link': 0.8,
}


def _repository_root() -> Path | None:
    test_path = Path(__file__).resolve()
    for candidate in (test_path, *test_path.parents):
        if (candidate / 'config' / 'robot' / 'robot_params.yaml').is_file():
            return candidate
    return None


def _params_path() -> Path:
    repository_root = _repository_root()
    if repository_root is not None:
        return repository_root / 'config' / 'robot' / 'robot_params.yaml'

    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_share_directory,
        )
    except ImportError as exc:
        raise RuntimeError('No source or installed robot_params.yaml found') from exc
    try:
        return (
            Path(get_package_share_directory('vehicle_description'))
            / 'config'
            / 'robot'
            / 'robot_params.yaml'
        )
    except PackageNotFoundError as exc:
        raise RuntimeError('No source or installed robot_params.yaml found') from exc


def _real_params_path() -> Path:
    repository_root = _repository_root()
    if repository_root is None:
        pytest.skip('real hardware parameter source is not available')
    return repository_root / 'config' / 'robot' / 'robot_params_real.yaml'


def _load_module(path: Path):
    spec = importlib.util.spec_from_file_location('controller_config_generator', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load controller generator from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_robot_params_are_flat_and_exact():
    params = yaml.safe_load(_params_path().read_text(encoding='utf-8'))

    assert isinstance(params, dict)
    assert set(params) == set(EXPECTED_PARAMS)
    assert all(
        isinstance(value, (int, float)) and not isinstance(value, bool)
        for value in params.values()
    )
    assert params == EXPECTED_PARAMS


def test_controller_config_is_derived_from_robot_params(tmp_path):
    repository_root = _repository_root()
    if repository_root is None:
        pytest.skip('controller template source is not available')

    generator = _load_module(
        repository_root
        / 'ros2_ws'
        / 'src'
        / 'vehicle_control'
        / 'cmake'
        / 'generate_controller_config.py'
    )
    output_path = tmp_path / 'mecanum_controllers.yaml'
    generator.generate(
        _params_path(),
        repository_root
        / 'ros2_ws'
        / 'src'
        / 'vehicle_control'
        / 'config'
        / 'mecanum_controllers.yaml.in',
        output_path,
    )
    config = yaml.safe_load(output_path.read_text(encoding='utf-8'))
    kinematics = config['mecanum_drive_controller']['ros__parameters'][
        'kinematics'
    ]

    assert kinematics['wheels_radius'] == EXPECTED_PARAMS['wheel_radius']
    assert kinematics['sum_of_robot_center_projection_on_X_Y_axis'] == pytest.approx(
        EXPECTED_PARAMS['wheel_base_x'] + EXPECTED_PARAMS['wheel_base_y']
    )


def test_real_lidar_mount_matches_measured_profile():
    """Prevent the simulation mount from replacing the hardware calibration."""
    profile = yaml.safe_load(_real_params_path().read_text(encoding='utf-8'))
    assert tuple(profile['lidar_offset_' + axis] for axis in ('x', 'y', 'z', 'yaw')) == (
        0.200, 0.0, 0.0655, 0.06,
    )


def test_firmware_config_is_generated_from_the_real_profile():
    repository_root = _repository_root()
    if repository_root is None:
        pytest.skip('firmware config generator source is not available')

    generator = _load_module(
        repository_root
        / 'firmware'
        / 'esp32_mecanum_controller'
        / 'scripts'
        / 'build'
        / 'generate_robot_config.py'
    )
    simulation = generator.load_params(_params_path())
    real = generator.load_params(_real_params_path())
    generator.validate_parameter_sets(simulation, real)

    generated_header = generator.generate_header(real)
    committed_header = (
        repository_root
        / 'firmware'
        / 'esp32_mecanum_controller'
        / 'include'
        / 'robot_config.h'
    ).read_text(encoding='utf-8')
    assert committed_header == generated_header
    for name in real:
        assert f'inline constexpr float {name} =' in generated_header
