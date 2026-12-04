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

"""Package the drive bridge ROS node and its Python modules."""

from setuptools import find_packages, setup


setup(
    name='vehicle_robot_link',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/vehicle_robot_link']),
        ('share/vehicle_robot_link', ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='Truong Dong Duy',
    maintainer_email='duy.truongdong1808@hcmut.edu.vn',
    description='Authenticated UDP drive bridge for the physical robot.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'drive_bridge = vehicle_robot_link.drive_bridge:main',
        'return_home = vehicle_robot_link.return_home:main',
        'nav_supervisor = vehicle_robot_link.nav_supervisor:main',
    ]},
)
