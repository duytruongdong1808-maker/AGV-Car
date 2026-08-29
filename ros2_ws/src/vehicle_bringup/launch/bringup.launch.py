import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory('vehicle_simulation')
    loc_share = get_package_share_directory('vehicle_localization')
    nav_share = get_package_share_directory('vehicle_navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    nav2 = LaunchConfiguration('nav2')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('nav2', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'headless': headless,
        }.items(),
    )

    # mecanum_drive_controller wants a TwistStamped reference; Nav2 and the
    # teleop tools both speak plain Twist on /cmd_vel.
    adapter = Node(
        package='vehicle_bringup',
        executable='twist_to_stamped.py',
        name='cmd_vel_stamped_adapter',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'slam.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(slam),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(nav2),
    )

    # Both costmaps need a TF chain that reaches map, and the global one gives
    # up early if it is not there yet. slam_toolbox cannot publish map -> odom
    # until the robot has spawned, controllers are active and a first scan has
    # arrived, so Nav2 waits for that to settle.
    delayed_navigation = TimerAction(period=12.0, actions=[navigation])

    visualization = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(args + [
        simulation,
        adapter,
        mapping,
        delayed_navigation,
        visualization,
    ])
