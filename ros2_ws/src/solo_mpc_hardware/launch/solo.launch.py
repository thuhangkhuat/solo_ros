"""MPC controller and solo_link for the real Solo; start solo_bridge, LD19 and camera separately.

    ros2 launch solo_mpc_hardware solo.launch.py run_dir:=/ros2_ws/runs/<name>

Nothing here arms, changes mode or takes off. After a manual GUIDED takeoff to
flight_altitude through the bridge services, `ros2 service call /mpc/enable
std_srvs/srv/SetBool "{data: true}"` hands velocity commands to the MPC.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    arguments = ['--fleet', get('settings'), '--scenario', get('scenario'), '--settings', get('settings')]
    if get('run_dir'):
        Path(get('run_dir')).mkdir(parents=True, exist_ok=True)
        arguments += ['--run-dir', get('run_dir')]
    parameters = [{'use_sim_time': False}]
    return [
        Node(package='solo_mpc_hardware', executable='controller', arguments=arguments,
             parameters=parameters, output='screen',
             remappings=[('/uav1/scan', get('scan_topic'))]),
        Node(package='solo_mpc_hardware', executable='solo_link', arguments=arguments,
             parameters=parameters, output='screen'),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory('solo_mpc_hardware')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('settings', default_value=str(config / 'solo.yaml'),
                              description='Fleet + controller + solo_link settings'),
        DeclareLaunchArgument('scenario', default_value=str(config / 'field.yaml')),
        DeclareLaunchArgument('scan_topic', default_value=['/', EnvironmentVariable('SOLO_NAME', default_value='solo3'), '/scan'],
                              description='LD19 LaserScan of this Solo (/<SOLO_NAME>/scan)'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Logs: mpc.jsonl, solo_link.jsonl, optimizer-inputs/'),
        OpaqueFunction(function=nodes),
    ])
