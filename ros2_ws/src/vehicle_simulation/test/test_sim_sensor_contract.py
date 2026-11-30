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

import os
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]


class SimSensorContractTest(unittest.TestCase):
    def test_simulated_odometry_script_is_executable(self):
        script = PACKAGE / 'scripts/simulated_odometry'
        self.assertTrue(os.access(script, os.X_OK), str(script))

    def test_simulated_odometry_script_has_lf_line_endings(self):
        script = PACKAGE / 'scripts/simulated_odometry'
        self.assertNotIn(b'\r', script.read_bytes(), str(script))

    def test_xacro_exposes_a_separate_gazebo_imu_sensor(self):
        root = ET.parse(
            PACKAGE.parent / 'vehicle_description/urdf/vehicle.urdf.xacro'
        ).getroot()
        imu = root.find('./gazebo[@reference="imu_link"]/sensor[@type="imu"]')
        self.assertIsNotNone(imu)
        self.assertEqual(imu.findtext('topic'), '/imu/data')
        self.assertEqual(float(imu.findtext('update_rate')), 100.0)

    def test_launch_keeps_truth_isolated_and_routes_controller_odom_away(self):
        launch = (PACKAGE / 'launch/sim.launch.py').read_text(encoding='utf-8')
        self.assertIn('/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', launch)
        self.assertIn('/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU', launch)
        self.assertIn("'--controller', 'mecanum_drive_controller'", launch)
        self.assertIn('~/odometry:=/simulation/four_wheel_controller/odometry', launch)
        self.assertIn('~/tf_odometry:=/simulation/four_wheel_controller/tf', launch)
        self.assertIn("executable='simulated_odometry'", launch)
        for world in (PACKAGE / 'worlds').glob('*.sdf'):
            self.assertIn(
                'filename="gz-sim-imu-system" name="gz::sim::systems::Imu"',
                world.read_text(encoding='utf-8'),
                world.name,
            )

    def test_simulated_odometry_starts_with_ros_sim_time_override(self):
        import rclpy
        from vehicle_simulation.simulated_odometry_node import SimulatedOdometryNode

        profile = PACKAGE.parents[2] / 'config/robot/robot_params.yaml'
        rclpy.init(args=[
            '--ros-args', '-p', 'use_sim_time:=true',
            '-p', f'robot_params_file:={profile}',
        ])
        try:
            node = SimulatedOdometryNode()
            try:
                self.assertTrue(node.get_parameter('use_sim_time').value)
            finally:
                node.destroy_node()
        finally:
            rclpy.shutdown()

    def test_sensor_odometry_node_does_not_subscribe_to_ground_truth(self):
        node = (
            PACKAGE / 'vehicle_simulation/simulated_odometry_node.py'
        ).read_text(encoding='utf-8')
        self.assertNotIn('/ground_truth/odom', node)
        self.assertIn("'/joint_states'", node)
        self.assertIn("'/imu/data'", node)
        self.assertIn("'/odom'", node)


if __name__ == '__main__':
    unittest.main()
