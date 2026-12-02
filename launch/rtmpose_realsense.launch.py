"""RealSense -> person_tracker_3d (YOLO + RTMPose + depth) -> SORT -> MPC, all in base_link.

  ros2 launch sort_mpc_nav rtmpose_realsense.launch.py cam_z:=1.0      # real camera
  ros2 launch sort_mpc_nav rtmpose_realsense.launch.py camera:=fake    # no hardware

Tunable node settings live in config/person_tracker.yaml (params_file:= to use another copy).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('sort_mpc_nav')
    arg = LaunchConfiguration

    args = [
        DeclareLaunchArgument('camera', default_value='realsense',
                              description="'realsense': start the driver, 'fake': test photo + flat "
                                          "depth, 'none': camera topics come from elsewhere"),
        # Where the camera is on the robot: base_link -> camera_link, meters and radians.
        # x forward, y left, z up from base_link; pitch > 0 tilts the camera down.
        DeclareLaunchArgument('cam_x', default_value='0.0'),
        DeclareLaunchArgument('cam_y', default_value='0.0'),
        DeclareLaunchArgument('cam_z', default_value='0.0'),
        DeclareLaunchArgument('cam_roll', default_value='0.0'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0'),
        DeclareLaunchArgument('cam_yaw', default_value='0.0'),
        DeclareLaunchArgument('device', default_value='auto',
                              description="'auto' (GPU if available), 'cpu' or 'cuda:0'"),
        DeclareLaunchArgument('pose_backend', default_value='mmpose',
                              description="'mmpose' or 'rtmlib' (ONNX, no mmcv)"),
        DeclareLaunchArgument('detector_model',
                              default_value=os.path.join(share, 'models', 'yolov8n.pt'),
                              description='YOLO weights (.pt) or TensorRT engine (.engine)'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'person_tracker.yaml'),
                              description='Node settings (thresholds, SORT, MPC weights)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Start foxglove_bridge on ws://<this machine>:8765'),
        DeclareLaunchArgument('mpc', default_value='true'),
    ]
    params_file = arg('params_file')

    return LaunchDescription(args + [
        # Real camera (the driver also publishes camera_link -> camera_color_optical_frame)
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            namespace='/',  # the driver defaults to /camera/camera/...; this gives /camera/...
            output='screen',
            condition=LaunchConfigurationEquals('camera', 'realsense'),
            parameters=[{
                'enable_color': True,
                'enable_depth': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'rgb_camera.color_profile': '640x480x15',
                'depth_module.depth_profile': '640x480x15',
                # Depth reprojected into the color camera so pixel (u, v) means the same spot in both
                'align_depth.enable': True,
                'enable_sync': True,
                'pointcloud.enable': False,
            }],
        ),

        # Fake camera: test photo + the optical-frame TF the driver would have published
        Node(
            package='sort_mpc_nav',
            executable='fake_rgbd_publisher.py',
            name='fake_rgbd_publisher',
            output='screen',
            condition=LaunchConfigurationEquals('camera', 'fake'),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='fake_optical_tf',
            arguments=['0', '0', '0', '-1.5708', '0', '-1.5708',
                       'camera_link', 'camera_color_optical_frame'],
            condition=LaunchConfigurationEquals('camera', 'fake'),
        ),

        # Camera mount: base_link -> camera_link (measure this on the robot / tripod)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_mount_tf',
            arguments=[arg('cam_x'), arg('cam_y'), arg('cam_z'),
                       arg('cam_yaw'), arg('cam_pitch'), arg('cam_roll'),
                       'base_link', 'camera_link'],
        ),

        Node(
            package='sort_mpc_nav',
            executable='person_tracker_3d.py',
            name='person_tracker_3d',
            output='screen',
            parameters=[params_file, {
                'device': arg('device'),
                'pose_backend': arg('pose_backend'),
                'detector_model': arg('detector_model'),
            }],
        ),
        Node(
            package='sort_mpc_nav',
            executable='sort_tracker.py',
            name='sort_tracker',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='sort_mpc_nav',
            executable='mpc_planner.py',
            name='mpc_planner',
            output='screen',
            parameters=[params_file],
            condition=IfCondition(arg('mpc')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(share, 'config', 'person_tracker.rviz')],
            condition=IfCondition(arg('rviz')),
        ),
        # Foxglove (app.foxglove.dev or the desktop app) connects here instead of / next to RViz
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{'port': 8765}],
            condition=IfCondition(arg('foxglove')),
        ),
    ])
