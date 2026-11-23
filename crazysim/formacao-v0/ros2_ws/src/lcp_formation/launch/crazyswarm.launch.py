"""Crazyswarm2 server with an LCP config. Lighthouse: no mocap node, no joystick.

  ros2 launch lcp_formation crazyswarm.launch.py config:=hw backend:=cflib
  ros2 launch lcp_formation crazyswarm.launch.py config:=sim backend:=cflib   # CrazySim
  ros2 launch lcp_formation crazyswarm.launch.py config:=sim backend:=sim     # Crazyswarm2 sim
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution


def generate_launch_description():
    share = get_package_share_directory('lcp_formation')
    crazyflie_launch = os.path.join(get_package_share_directory('crazyflie'), 'launch', 'launch.py')
    yaml = PathJoinSubstitution([share, 'config', [TextSubstitution(text='crazyflies_'),
                                                    LaunchConfiguration('config'),
                                                    TextSubstitution(text='.yaml')]])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='sim', description='hw or sim'),
        DeclareLaunchArgument('backend', default_value='cflib', description='cflib, cpp or sim'),
        DeclareLaunchArgument('rviz', default_value='False'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(crazyflie_launch),
            launch_arguments={
                'crazyflies_yaml_file': yaml,
                'backend': LaunchConfiguration('backend'),
                'mocap': 'False',
                'teleop': 'False',
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
    ])
