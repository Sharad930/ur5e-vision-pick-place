import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = os.path.expanduser('~/ur5e_pick_place_ws')
    bridge_cfg = os.path.join(
        ws_dir, 'src/ur5e_shelf_pick/config/ros_gz_bridge.yaml'
    )
    detector_script = os.path.join(ws_dir, 'yolo_3d_detector.py')

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_camera_link',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '1.20',
                '--roll', '0.0', '--pitch', '0.52', '--yaw', '0.0',
                '--frame-id', 'world', '--child-frame-id', 'camera_link',
            ],
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_to_optical',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', '-1.5708', '--pitch', '0.0', '--yaw', '-1.5708',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_optical_frame',
            ],
            parameters=[{'use_sim_time': True}],
        ),
        ExecuteProcess(
            cmd=['python3', detector_script],
            output='screen',
        ),
    ])
