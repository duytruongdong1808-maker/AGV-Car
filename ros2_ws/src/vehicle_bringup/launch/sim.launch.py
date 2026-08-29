from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('vehicle_simulation'),'launch','sim.launch.py')))
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(get_package_share_directory('vehicle_navigation'),'rviz','navigation.rviz')], parameters=[{'use_sim_time':True}])
    adapter = Node(package='vehicle_bringup', executable='twist_to_stamped.py', parameters=[{'use_sim_time': True}])
    return LaunchDescription([sim,rviz,adapter])
