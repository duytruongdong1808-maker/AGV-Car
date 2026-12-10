import os
import sys

if (os.path.basename(sys.argv[0]) == 'ros2' and 'launch' in sys.argv
        and 'sim:=true' in sys.argv
        and os.environ.get('ROS_DOMAIN_ID') == '187'
        and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
        and os.environ.get('GZ_PARTITION', '').startswith('agv_minimal_nav_')):
    from launch_ros.actions import Node
    original = Node.__init__
    def isolate_fault_source(self, *args, **kwargs):
        node = (kwargs.get('package'), kwargs.get('executable'))
        if os.environ.get('AGV_SENSOR_FAULT_CASE') == 'tf-delay':
            if node == ('vehicle_simulation', 'simulated_odometry'):
                kwargs['remappings'] = [*kwargs.get('remappings', ()), ('/tf', '/audit/tf_upstream')]
        elif node == ('vehicle_lidar', 'footprint_filter'):
            kwargs['remappings'] = [*kwargs.get('remappings', ()), ('/scan', '/audit/scan_upstream')]
        return original(self, *args, **kwargs)
    Node.__init__ = isolate_fault_source
