"""LD19 LiDAR + C270 camera / AprilTag in one launch.

    ros2 launch solo_bridge sensors.launch.py
    ros2 launch solo_bridge sensors.launch.py camera:=false          # LiDAR only
    ros2 launch solo_bridge sensors.launch.py lidar_z:=0.1 lidar_yaw:=0.0

Everything under the vehicle name (vehicle:=, default $SOLO_NAME, else solo3):
Topics: /<v>/scan, /<v>/camera/{image_raw,image_rect,camera_info,detections};
TF <v>/base_link -> <v>/base_laser, <v>/base_link -> <v>/camera_optical -> <v>/tag36h11:<id>.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration as LC


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('solo_bridge'), 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value=EnvironmentVariable('SOLO_NAME', default_value='solo3')),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        # LiDAR mount in base_link (FLU). Keep equal to lidar_mount in solo_mpc_hardware/config/solo.yaml.
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.04'),  # scan plane: base +1.5 cm, +~2.5 cm
        DeclareLaunchArgument('lidar_yaw', default_value='-1.5708'),  # LD19 0 deg = 90 deg right of the nose
        DeclareLaunchArgument('camera_device', default_value='/dev/c270'),
        DeclareLaunchArgument('camera_fps', default_value='20.0'),
        DeclareLaunchArgument('camera_preview_fps', default_value='5.0'),
        DeclareLaunchArgument('camera_driver', default_value='opencv', choices=['opencv', 'v4l2']),
        # Each include in its own scoped group: in Humble the launch arguments of an include
        # (x, y, z, yaw) otherwise leak into the next one and moved the camera TF to the LiDAR's z.
        GroupAction(scoped=True, condition=IfCondition(LC('lidar')), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'ld19.launch.py')),
                launch_arguments={'vehicle': LC('vehicle'), 'x': LC('lidar_x'), 'y': LC('lidar_y'),
                                  'z': LC('lidar_z'), 'yaw': LC('lidar_yaw')}.items()),
        ]),
        # Camera mount pose keeps the defaults of camera.launch.py (pointing down)
        GroupAction(scoped=True, condition=IfCondition(LC('camera')), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'camera.launch.py')),
                launch_arguments={'vehicle': LC('vehicle'), 'device': LC('camera_device'), 'fps': LC('camera_fps'),
                                  'driver': LC('camera_driver'), 'preview_fps': LC('camera_preview_fps')}.items()),
        ]),
    ])
