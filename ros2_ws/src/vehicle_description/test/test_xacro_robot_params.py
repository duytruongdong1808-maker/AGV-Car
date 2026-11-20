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


@pytest.fixture(scope='module')
def model():
    xacro = pytest.importorskip('xacro')
    params_path, xacro_path = _installed_description_files()
    params = yaml.safe_load(params_path.read_text(encoding='utf-8'))
    root = ET.fromstring(xacro.process_file(str(xacro_path)).toxml())
    return params, root


def test_xacro_expands_the_installed_shared_robot_params(model):
    params, root = model
    for name, prefix in (('base_link', 'chassis'), ('conveyor_link', 'conveyor')):
        link = _link(root, name)
        box = link.find('./collision/geometry/box')
        assert box is not None
        assert [float(value) for value in box.attrib['size'].split()] == [
            params[f'{prefix}_length'], params[f'{prefix}_width'],
            params[f'{prefix}_height'],
        ]
        assert _float_attribute(link.find('./inertial/mass'), 'value') == (
            params[f'mass_{name}']
        )
        mass = params[f'mass_{name}']
        length, width, height = (
            params[f'{prefix}_{dimension}']
            for dimension in ('length', 'width', 'height')
        )
        inertia = link.find('./inertial/inertia')
        for axis, expected in (
            ('ixx', mass * (width**2 + height**2) / 12),
            ('iyy', mass * (length**2 + height**2) / 12),
            ('izz', mass * (length**2 + width**2) / 12),
        ):
            assert _float_attribute(inertia, axis) == pytest.approx(expected)

    for name, expected in (
        ('base_footprint_joint', [0.0, 0.0, params['chassis_center_z']]),
        ('conveyor_joint', [params['conveyor_offset_x'], 0.0,
                            params['conveyor_offset_z']]),
        ('lidar_joint', [params['lidar_offset_x'], params['lidar_offset_y'],
                         params['lidar_offset_z']]),
    ):
        origin = _joint(root, name).find('./origin')
        assert [float(value) for value in origin.attrib['xyz'].split()] == expected

    origin = _joint(root, 'lidar_joint').find('./origin')
    assert [float(value) for value in origin.attrib['rpy'].split()] == [
        0.0, 0.0, params['lidar_offset_yaw'],
    ]

    lidar = _link(root, 'lidar_link')
    assert _float_attribute(lidar.find('./inertial/mass'), 'value') == (
        params['mass_lidar_link']
    )
    cylinder = lidar.find('./collision/geometry/cylinder')
    assert _float_attribute(cylinder, 'radius') == 0.035
    assert _float_attribute(cylinder, 'length') == 0.026
    inertia = lidar.find('./inertial/inertia')
    transverse = params['mass_lidar_link'] * (3 * 0.035**2 + 0.026**2) / 12
    assert _float_attribute(inertia, 'ixx') == pytest.approx(transverse)
    assert _float_attribute(inertia, 'iyy') == pytest.approx(transverse)
    assert _float_attribute(inertia, 'izz') == pytest.approx(
        params['mass_lidar_link'] * 0.035**2 / 2
    )
    assert not any('conveyor_support' in link.attrib['name']
                   for link in root.findall('./link'))


def test_meshes_use_world_frame_millimetre_contract(model):
    params, root = model
    base_z = params['chassis_center_z']
    expected = {
        'base_link': (['chassis', 'motors', 'electronics', 'lidar_box', 'lidar_rails'],
                      [0.0, 0.0, -base_z]),
        'conveyor_link': (['conveyor_belt', 'conveyor_frame', 'conveyor_rollers',
                           'conveyor_supports', 'conveyor_hardware'],
                          [-params['conveyor_offset_x'], 0.0,
                           -base_z - params['conveyor_offset_z']]),
        'lidar_link': (['lds02rr'],
                       [-params['lidar_offset_x'],
                        -params['lidar_offset_y'],
                        -base_z - params['lidar_offset_z']]),
    }
    for name, short, x_sign, y_sign in (
        ('front_left', 'fl', 1, 1), ('front_right', 'fr', 1, -1),
        ('rear_left', 'rl', -1, 1), ('rear_right', 'rr', -1, -1),
    ):
        expected[f'{name}_wheel_link'] = (
            [f'wheel_{short}'],
            [-x_sign * params['wheel_base_x'],
             -y_sign * params['wheel_base_y'],
             -params['wheel_radius']],
        )
    assert len(root.findall('./link/visual/geometry/mesh')) == 15
    for link_name, (files, origin) in expected.items():
        visuals = _link(root, link_name).findall('./visual')
        assert len(visuals) == len(files)
        assert {visual.find('./geometry/mesh').attrib['filename']
                for visual in visuals} == {
            f'package://vehicle_description/meshes/orc_k2/{file}.stl'
            for file in files
        }
        for visual in visuals:
            mesh = visual.find('./geometry/mesh')
            assert mesh.attrib['scale'] == '0.001 0.001 0.001'
            transform = visual.find('./origin')
            assert [float(v) for v in transform.attrib['xyz'].split()] == (
                pytest.approx(origin)
            )
            assert [float(v) for v in transform.attrib['rpy'].split()] == [0, 0, 0]


def test_mecanum_cylindrical_contact_and_friction_are_preserved(model):
    params, root = model
    for name, x_sign, y_sign, fdir in (
        ('front_left', 1, 1, '1 -1 0'), ('front_right', 1, -1, '1 1 0'),
        ('rear_left', -1, 1, '1 1 0'), ('rear_right', -1, -1, '1 -1 0'),
    ):
        wheel = _link(root, f'{name}_wheel_link')
        cylinder = wheel.find('./collision/geometry/cylinder')
        assert _float_attribute(cylinder, 'radius') == params['wheel_radius']
        assert _float_attribute(cylinder, 'length') == params['wheel_width']
        assert wheel.find('./collision/origin').attrib['rpy'] == '1.5708 0 0'
        joint = _joint(root, f'{name}_wheel_joint')
        assert joint.attrib['type'] == 'continuous'
        assert joint.find('./axis').attrib['xyz'] == '0 1 0'
        assert [float(v) for v in joint.find('./origin').attrib['xyz'].split()] == [
            x_sign * params['wheel_base_x'], y_sign * params['wheel_base_y'],
            params['wheel_radius'] - params['chassis_center_z'],
        ]
        assert _float_attribute(wheel.find('./inertial/mass'), 'value') == (
            params['mass_wheel_link']
        )
        inertia = wheel.find('./inertial/inertia')
        transverse = params['mass_wheel_link'] * (
            3 * params['wheel_radius']**2 + params['wheel_width']**2
        ) / 12
        for axis in ('ixx', 'izz'):
            assert _float_attribute(inertia, axis) == pytest.approx(transverse)
        assert _float_attribute(inertia, 'iyy') == pytest.approx(
            params['mass_wheel_link'] * params['wheel_radius']**2 / 2
        )
        assert wheel.find('./inertial/origin').attrib.get('rpy', '0 0 0') == '0 0 0'
        ode = root.find(
            f'./gazebo[@reference="{name}_wheel_link"]/collision/surface/friction/ode'
        )
        assert float(ode.findtext('mu')) == 1.0
        assert float(ode.findtext('mu2')) == 0.08
        assert ode.findtext('fdir1') == fdir
        assert list(ode.find('fdir1').attrib.values()) == ['base_footprint']
        assert float(ode.findtext('slip1')) == 0.0
        assert float(ode.findtext('slip2')) == 0.02


def test_gpu_lidar_matches_real_scan_layout(model):
    _, root = model
    sensor = root.find('./gazebo[@reference="lidar_link"]/sensor')
    assert sensor.attrib['type'] == 'gpu_lidar'
    assert float(sensor.findtext('update_rate')) == 5
    assert sensor.findtext('topic') == 'scan'
    assert sensor.findtext('gz_frame_id') == 'lidar_link'
    for path, expected in (
        ('scan/horizontal/samples', 360), ('scan/horizontal/resolution', 1),
        ('scan/horizontal/min_angle', 0.0),
        ('scan/horizontal/max_angle', 6.265732),
        ('range/min', 0.05), ('range/max', 6.0), ('range/resolution', 0.01),
        ('noise/mean', 0.0), ('noise/stddev', 0.01),
    ):
        assert float(sensor.findtext(f'lidar/{path}')) == expected
    assert sensor.find('./lidar/noise').attrib['type'] == 'gaussian'
