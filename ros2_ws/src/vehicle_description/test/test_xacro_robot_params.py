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

import math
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
        assert _float_attribute(cylinder, 'radius') < params['wheel_radius']
        assert _float_attribute(cylinder, 'length') == params['wheel_width']

        origin = _joint(root, f'{wheel_name}_wheel_joint').find('./origin')
        assert origin is not None
        x, y, _z = (float(value) for value in origin.attrib['xyz'].split())
        assert x == expected_x
        assert y == expected_y

        mass = wheel.find('./inertial/mass')
        assert mass is not None
        roller_links = root.findall('./link')
        roller_links = [
            link for link in roller_links
            if link.attrib['name'].startswith(f'{wheel_name}_roller_')
        ]
        total_mass = _float_attribute(mass, 'value') + sum(
            _float_attribute(link.find('./inertial/mass'), 'value')
            for link in roller_links
        )
        assert total_mass == pytest.approx(params['mass_wheel_link'])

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


def test_mecanum_contact_rolls_on_passive_45_degree_rollers():
    xacro = pytest.importorskip('xacro')
    params_path, xacro_path = _installed_description_files()
    params = yaml.safe_load(params_path.read_text(encoding='utf-8'))
    params.update(yaml.safe_load(params_path.with_name('mecanum_wheels.yaml').read_text()))
    root = ET.fromstring(xacro.process_file(str(xacro_path)).toxml())
    handedness = {}
    for wheel_name in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        hub = _link(root, f'{wheel_name}_wheel_link')
        hub_radius = float(hub.find('./collision/geometry/cylinder').attrib['radius'])
        assert hub_radius < params['wheel_radius'] - params['wheel_roller_radius']
        joints = [
            joint for joint in root.findall('./joint')
            if joint.find('./parent').attrib['link'] == f'{wheel_name}_wheel_link'
        ]
        assert len(joints) == params['wheel_roller_count']
        for joint in joints:
            assert joint.attrib['type'] == 'continuous'
            axis = tuple(float(value) for value in joint.find('./axis').attrib['xyz'].split())
            assert sum(value**2 for value in axis) == pytest.approx(1.0)
            assert abs(axis[1]) == pytest.approx(math.cos(math.pi / 4))
            assert axis[2] == pytest.approx(0.0)
            origin = joint.find('./origin')
            x, y, z = (float(value) for value in origin.attrib['xyz'].split())
            angle = float(origin.attrib['rpy'].split()[1])
            # The roller axle stays tangent to the rim and inclined to the
            # driven wheel axle as the roller position moves around the rim.
            assert x * math.cos(angle) - z * math.sin(angle) == pytest.approx(0.0)
            assert y == 0.0
            roller = _link(root, joint.find('./child').attrib['link'])
            radius = float(roller.find('./collision/geometry/cylinder').attrib['radius'])
            assert math.hypot(x, z) + radius == pytest.approx(params['wheel_radius'])
            hardware_joint = root.find(f'./ros2_control/joint[@name="{joint.attrib["name"]}"]')
            assert hardware_joint is not None
            assert hardware_joint.find('./command_interface') is None
            assert hardware_joint.find('./state_interface[@name="position"]') is not None
            assert float(joint.find('./dynamics').attrib['friction']) == 0.0
        handedness[wheel_name] = math.copysign(1, axis[1])
    assert handedness['front_left'] == handedness['rear_right']
    assert handedness['front_right'] == handedness['rear_left']
    assert handedness['front_left'] == -handedness['front_right']
