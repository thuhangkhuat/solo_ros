"""Logitech C270 -> rectify -> AprilTag detection for one Solo, under /<vehicle>/camera.

    ros2 launch solo_bridge camera.launch.py                 # OpenCV driver, 20 Hz, vehicle = $SOLO_NAME
    ros2 launch solo_bridge camera.launch.py fps:=20 preview_fps:=5
    ros2 launch solo_bridge camera.launch.py driver:=v4l2    # 30 Hz; needed for calibration COMMIT

Topics: /<vehicle>/camera/{image_raw,image_raw/compressed,camera_info,image_rect,detections}
TF:     <vehicle>/base_link -> <vehicle>/camera_optical -> <vehicle>/tag36h11:<id>

v4l2_camera 0.6.2 cannot set a frame rate, hence the OpenCV driver (c270_camera) by default.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# Camera mounting pose in base_link (FLU, origin = centre of the 4 motors, motor plane).
# C270 in the Solo gimbal's GoPro slot, gimbal pitched -90 deg: lens 10 cm towards the
# nose, 2 cm to the vehicle's right, 14 cm below the motor plane (measured 2026-12-02).
# Pointing straight down, image top towards the nose. Forward-facing: roll:=-1.5708 yaw:=-1.5708
POSE = {'x': '0.10', 'y': '-0.02', 'z': '-0.14',
        'roll': '3.14159', 'pitch': '0.0', 'yaw': '-1.5708'}
TAG36H11_IDS = 587   # every code of the family: listed ids only are detected once tag.frames is set


def nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    v = get('vehicle').strip('/')
    ns = f'{v}/camera'
    optical = f'{v}/camera_optical'
    share = get_package_share_directory('solo_bridge')
    apriltag_cfg = os.path.join(share, 'config', 'apriltag.yaml')
    # file:// URL so the calibrator's COMMIT can write the calibration back to this file
    info_url = 'file://' + os.path.join(share, 'config', 'c270_640x480.yaml')
    tf_args = []
    for k in POSE:
        tf_args += ['--' + k, get(k)]

    # Both drivers publish image_raw (+ /compressed) and camera_info in /<vehicle>/camera
    if get('driver') == 'opencv':
        driver = Node(
            package='solo_bridge', executable='c270_camera', name='c270_camera', namespace=ns,
            output='screen',
            parameters=[{
                'video_device': get('device'),
                'width': 640, 'height': 480,
                'fps': float(get('fps')),
                'preview_fps': float(get('preview_fps')),
                'camera_frame_id': optical,
                'camera_info_url': info_url,
            }, os.path.join(share, 'config', 'camera.yaml')])
    else:
        driver = Node(
            package='v4l2_camera', executable='v4l2_camera_node', name='v4l2_camera', namespace=ns,
            output='screen',
            parameters=[{
                'video_device': get('device'),
                'image_size': [640, 480],
                'pixel_format': 'YUYV',
                'output_encoding': 'rgb8',
                'camera_frame_id': optical,
                'camera_info_url': info_url,
            }])

    # Tag TF frames carry the vehicle prefix, so two Solos seeing tag 0 publish
    # solo1/tag36h11:0 and solo3/tag36h11:0 instead of fighting over tag36h11:0
    # Per-id printed sizes (tag_sizes.yaml), the rest at apriltag.yaml `size`
    ids = list(range(TAG36H11_IDS))
    with open(apriltag_cfg) as f:
        default_size = float(yaml.safe_load(f)['/**']['ros__parameters']['size'])
    with open(os.path.join(share, 'config', 'tag_sizes.yaml')) as f:
        sizes = {int(k): float(val) for k, val in (yaml.safe_load(f) or {}).items()}
    tag_params = {'tag.ids': ids, 'tag.frames': [f'{v}/tag36h11:{i}' for i in ids],
                  'tag.sizes': [sizes.get(i, default_size) for i in ids]}

    container = ComposableNodeContainer(
        name='camera_container', namespace=ns,
        package='rclcpp_components', executable='component_container',
        output='screen',
        composable_node_descriptions=[
            # image_raw + camera_info -> image_rect
            ComposableNode(
                package='image_proc', plugin='image_proc::RectifyNode',
                name='rectify', namespace=ns,
                remappings=[('image', 'image_raw')]),
            # image_rect + camera_info -> detections + TF camera_optical -> tag
            ComposableNode(
                package='apriltag_ros', plugin='AprilTagNode',
                name='apriltag', namespace=ns,
                parameters=[apriltag_cfg, tag_params]),
        ])

    return [
        driver,
        container,
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_camera', namespace=v, output='screen',
             arguments=tf_args + ['--frame-id', f'{v}/base_link', '--child-frame-id', optical]),
    ]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=val) for k, val in POSE.items()]
    args += [
        DeclareLaunchArgument('vehicle', default_value=EnvironmentVariable('SOLO_NAME', default_value='solo3')),
        DeclareLaunchArgument('device', default_value='/dev/c270'),
        DeclareLaunchArgument('driver', default_value='opencv', choices=['opencv', 'v4l2']),
        DeclareLaunchArgument('fps', default_value='20.0', description='OpenCV capture and detection'),
        DeclareLaunchArgument('preview_fps', default_value='5.0',
                              description='OpenCV JPEG preview cap; 0 disables preview'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
