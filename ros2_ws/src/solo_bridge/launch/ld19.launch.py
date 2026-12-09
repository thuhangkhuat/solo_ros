"""LD19 LiDAR for one Solo: /<vehicle>/scan, TF <vehicle>/base_link -> <vehicle>/base_laser.

    ros2 launch solo_bridge ld19.launch.py                 # vehicle = $SOLO_NAME, else solo3
    ros2 launch solo_bridge ld19.launch.py vehicle:=solo1 yaw:=0.0
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

# Mounting pose of the LiDAR in the drone body frame (base_link): metres, radians
# yaw -90 deg: LD19 0 deg points 90 deg right of the nose (bench test 2026-12-02: object in
# front of the camera seen at +89 deg). Keep equal to lidar_mount in solo_mpc_hardware solo.yaml.
# z: base 1.5 cm above the motor plane + ~2.5 cm to the scan plane (LD19 is 33.5 mm tall)
POSE = {'x': '0.0', 'y': '0.0', 'z': '0.04', 'yaw': '-1.5708'}


def nodes(context):
    v = LaunchConfiguration('vehicle').perform(context).strip('/')
    cfg = os.path.join(get_package_share_directory('solo_bridge'), 'config', 'ld19.yaml')
    tf_args = []
    for k in POSE:
        tf_args += ['--' + k, LaunchConfiguration(k).perform(context)]
    return [
        # respawn: the driver exits if /dev/ld19 is missing; retry so a late plug-in
        # or a replug recovers without restarting the container
        Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node', name='ld19',
             namespace=v, parameters=[cfg, {'frame_id': f'{v}/base_laser'}],
             output='screen', respawn=True, respawn_delay=3.0),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_base_laser', namespace=v, output='screen',
             arguments=tf_args + ['--frame-id', f'{v}/base_link',
                                  '--child-frame-id', f'{v}/base_laser']),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument('vehicle', default_value=EnvironmentVariable('SOLO_NAME', default_value='solo3'))]
        + [DeclareLaunchArgument(k, default_value=val) for k, val in POSE.items()]
        + [OpaqueFunction(function=nodes)])
