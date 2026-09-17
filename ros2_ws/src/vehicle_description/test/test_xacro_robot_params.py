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

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

yaml = pytest.importorskip('yaml')


def _installed_description_files() -> tuple[Path, Path]:
    pytest.importorskip('ament_index_python.packages')
    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_share_directory,
        )
        share = Path(get_package_share_directory('vehicle_description'))
    except PackageNotFoundError as exc:
        pytest.skip(f'vehicle_description is not installed: {exc}')
    return (
        share / 'config' / 'robot' / 'robot_params.yaml',
        share / 'urdf' / 'vehicle.urdf.xacro',
    )


def _float_attribute(element: ET.Element, name: str) -> float:
    return float(element.attrib[name])


def _link(root: ET.Element, name: str) -> ET.Element:
    link = root.find(f'./link[@name="{name}"]')
    if link is None:
        raise AssertionError(f'URDF does not contain link {name!r}')
    return link


def _joint(root: ET.Element, name: str) -> ET.Element:
    joint = root.find(f'./joint[@name="{name}"]')
    if joint is None:
        raise AssertionError(f'URDF does not contain joint {name!r}')
    return joint


def test_xacro_expands_the_installed_shared_robot_params():
    xacro = pytest.importorskip('xacro')
    params_path, xacro_path = _installed_description_files()
    params = yaml.safe_load(params_path.read_text(encoding='utf-8'))

    document = xacro.process_file(str(xacro_path))
    root = ET.fromstring(document.toxml())

    base_link = _link(root, 'base_link')
    base_box = base_link.find('./visual/geometry/box')
    assert base_box is not None
    assert [float(value) for value in base_box.attrib['size'].split()] == [
        params['chassis_length'],
        params['chassis_width'],
        params['chassis_height'],
    ]
    base_mass = base_link.find('./inertial/mass')
    assert base_mass is not None
    assert _float_attribute(base_mass, 'value') == params['mass_base_link']

    conveyor = _link(root, 'conveyor_link')
    conveyor_mass = conveyor.find('./inertial/mass')
    assert conveyor_mass is not None
    assert _float_attribute(conveyor_mass, 'value') == params['mass_conveyor_link']
    conveyor_collision = conveyor.find('./collision/geometry/box')
    assert conveyor_collision is not None
    assert [float(value) for value in conveyor_collision.attrib['size'].split()] == [
        params['conveyor_length'],
        params['conveyor_width'],
        params['conveyor_height'],
    ]
    conveyor_origin = _joint(root, 'conveyor_joint').find('./origin')
    assert conveyor_origin is not None
    assert [float(value) for value in conveyor_origin.attrib['xyz'].split()] == [
        params['conveyor_offset_x'], 0.0, params['conveyor_offset_z'],
    ]

    expected_wheel_positions = {
        'front_left': (params['wheel_base_x'], params['wheel_base_y']),
        'front_right': (params['wheel_base_x'], -params['wheel_base_y']),
        'rear_left': (-params['wheel_base_x'], params['wheel_base_y']),
        'rear_right': (-params['wheel_base_x'], -params['wheel_base_y']),
    }
    for wheel_name, (expected_x, expected_y) in expected_wheel_positions.items():
        wheel = _link(root, f'{wheel_name}_wheel_link')
        cylinder = wheel.find('./visual/geometry/cylinder')
        assert cylinder is not None
        assert _float_attribute(cylinder, 'radius') == params['wheel_radius']
        assert _float_attribute(cylinder, 'length') == params['wheel_width']

        origin = _joint(root, f'{wheel_name}_wheel_joint').find('./origin')
        assert origin is not None
        x, y, _z = (float(value) for value in origin.attrib['xyz'].split())
        assert x == expected_x
        assert y == expected_y

        mass = wheel.find('./inertial/mass')
        assert mass is not None
        assert _float_attribute(mass, 'value') == params['mass_wheel_link']

    lidar = _link(root, 'lidar_link')
    lidar_mass = lidar.find('./inertial/mass')
    assert lidar_mass is not None
    assert _float_attribute(lidar_mass, 'value') == params['mass_lidar_link']
    lidar_origin = _joint(root, 'lidar_joint').find('./origin')
    assert lidar_origin is not None
    assert [float(value) for value in lidar_origin.attrib['xyz'].split()] == [
        params['lidar_offset_x'],
        params['lidar_offset_y'],
        params['lidar_offset_z'],
    ]
