import os
import sys

if (os.path.basename(sys.argv[0]) == 'ros2' and 'launch' in sys.argv
        and any(arg.endswith('/smoother_restart.launch.py') for arg in sys.argv)
        and os.environ.get('ROS_DOMAIN_ID') == '188'
        and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
        and os.environ.get('GZ_PARTITION', '').startswith('agv_smoother_restart_')):
    from launch_ros.actions import Node

    original = Node.__init__

    def guarded_navigation(self, *args, **kwargs):
        pair = kwargs.get('package'), kwargs.get('executable')
        if pair == ('nav2_velocity_smoother', 'velocity_smoother'):
            kwargs.update(package='vehicle_navigation', executable='guarded_velocity_smoother',
                          respawn=True, respawn_delay=1.0)
            remaps = [(source, target) for source, target in kwargs.get('remappings', ())
                      if source != 'cmd_vel']
            kwargs['remappings'] = [*remaps, ('cmd_vel', '/robot/nav2/controller_verified')]
        elif pair == ('nav2_collision_monitor', 'collision_monitor'):
            kwargs.update(package='vehicle_navigation', executable='guarded_collision_monitor')
            kwargs['parameters'] = [
                *kwargs.get('parameters', ()),
                {'enable_stamped_cmd_vel': False},
            ]
            kwargs['remappings'] = [
                *kwargs.get('remappings', ()),
                ('/cmd_vel_smoothed', '/robot/nav2/cmd_vel_limited'),
            ]
        elif pair == ('nav2_bt_navigator', 'bt_navigator'):
            kwargs['remappings'] = [
                *kwargs.get('remappings', ()), ('navigate_to_pose', '/robot/nav2/navigate_to_pose'),
            ]
        return original(self, *args, **kwargs)

    Node.__init__ = guarded_navigation
