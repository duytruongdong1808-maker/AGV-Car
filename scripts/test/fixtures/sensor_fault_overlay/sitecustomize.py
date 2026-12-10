import os
import sys

if (os.path.basename(sys.argv[0]) == 'ros2' and 'launch' in sys.argv
        and 'sim:=true' in sys.argv
        and os.environ.get('ROS_DOMAIN_ID') == '187'
        and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
        and os.environ.get('GZ_PARTITION', '').startswith('agv_minimal_nav_')):
    from launch_ros.actions import Node
    original = Node.__init__
    def isolate_scan(self, *args, **kwargs):
        if kwargs.get('package') == 'vehicle_lidar' and kwargs.get('executable') == 'footprint_filter':
            kwargs['remappings'] = [*kwargs.get('remappings', ()), ('/scan', '/audit/scan_upstream')]
        return original(self, *args, **kwargs)
    Node.__init__ = isolate_scan
