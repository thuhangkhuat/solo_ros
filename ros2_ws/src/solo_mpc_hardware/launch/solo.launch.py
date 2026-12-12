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
from solo_mpc_hardware.fleet import fleet_names, select_uav


def nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    arguments = ['--fleet', get('fleet'), '--scenario', get('scenario'), '--settings', get('settings')]
    if get('run_dir'):
        Path(get('run_dir')).mkdir(parents=True, exist_ok=True)
        arguments += ['--run-dir', get('run_dir')]
    names = fleet_names(get('fleet'))
    uav = select_uav(names, get('uav_name'))
    controller_args = arguments + (['--local-uav', uav] if len(names) > 1 else [])
    local_arguments = arguments + ['--uav', uav]
    parameters = [{'use_sim_time': False}]
    return [
        Node(package='solo_mpc_hardware', executable='controller', arguments=controller_args,
             parameters=parameters, output='screen',
             remappings=[(f'/{uav}/scan', get('scan_topic'))]),
        Node(package='solo_mpc_hardware', executable='solo_link', arguments=local_arguments,
             parameters=parameters, output='screen'),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory('solo_mpc_hardware')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('settings', default_value=str(config / 'solo.yaml'),
                              description='Fleet + controller + solo_link settings'),
        DeclareLaunchArgument('fleet', default_value=LaunchConfiguration('settings')),
        DeclareLaunchArgument('scenario', default_value=str(config / 'field.yaml')),
        DeclareLaunchArgument('uav_name', default_value='', description='Required for multi-UAV fleets'),
        DeclareLaunchArgument('scan_topic', default_value=['/', EnvironmentVariable('SOLO_NAME', default_value='solo3'), '/scan'],
                              description='LD19 LaserScan of this Solo (/<SOLO_NAME>/scan)'),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Logs: mpc.jsonl, solo_link.jsonl, optimizer-inputs/'),
        OpaqueFunction(function=nodes),
    ])
