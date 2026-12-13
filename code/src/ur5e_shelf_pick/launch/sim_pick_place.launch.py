import os
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('ur5e_shelf_pick')
    world_file = os.path.join(pkg_share, 'worlds', 'retail_shelf.sdf')
    urdf_file = os.path.join(pkg_share, 'urdf', 'ur5e_with_gripper.urdf.xacro')
    bridge_cfg = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    robot_description = {'robot_description': Command(['xacro ', urdf_file])}

    gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value='/opt/ros/jazzy/share'
    )
    gz_plugin_path = AppendEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/jazzy/lib'
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[robot_description, {'use_sim_time': True}],
    )
    spawn_robot = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'ur5e_with_gripper'],
        output='screen',
    )
    delayed_spawn = TimerAction(period=4.0, actions=[spawn_robot])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )
    jsb_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )
    arm_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'],
    )
    gripper_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
    )
    load_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[jsb_spawner, arm_spawner, gripper_spawner])
    )
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])
        ),
        launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true', 'launch_rviz': 'true'}.items(),
    )
    return LaunchDescription([gz_resource_path, gz_plugin_path, gz_sim, rsp, delayed_spawn, bridge, load_controllers, moveit_launch])
