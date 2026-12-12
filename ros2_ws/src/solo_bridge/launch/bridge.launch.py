"""solo_bridge for one Solo: topics and services under /<vehicle>.

    ros2 launch solo_bridge bridge.launch.py                  # vehicle = $SOLO_NAME, else solo3
    ros2 launch solo_bridge bridge.launch.py vehicle:=solo1
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('solo_bridge'), 'config', 'bridge.yaml')
    vehicle = LaunchConfiguration('vehicle')
    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value=EnvironmentVariable('SOLO_NAME', default_value='solo3'),
                              description='Vehicle name: topics /<vehicle>/..., e.g. solo3'),
        DeclareLaunchArgument('protocol', default_value=EnvironmentVariable(
            'BRIDGE_PROTOCOL', default_value='mavlink'), choices=['mavlink', 'text']),
        # Namespaced node (/<vehicle>/solo_bridge) so several bridges do not share a node name
        Node(package='solo_bridge', executable='bridge_node', name='solo_bridge', namespace=vehicle,
             parameters=[cfg, {'vehicle': vehicle, 'protocol': LaunchConfiguration('protocol')}], output='screen', emulate_tty=True),
    ])
