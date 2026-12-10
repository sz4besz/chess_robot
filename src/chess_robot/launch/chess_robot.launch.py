import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ur_driver_launch = os.path.join(
        get_package_share_directory('ur_robot_driver'),
        'launch',
        'ur_control.launch.py',
    )
    gripper_launch = os.path.join(
        get_package_share_directory('onrobot_rg_control'),
        'launch',
        'bringup.launch.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur3'),
        DeclareLaunchArgument('robot_ip', default_value='10.150.0.10'),
        DeclareLaunchArgument('gripper_ip', default_value='10.150.0.2'),
        DeclareLaunchArgument('use_fake_hardware', default_value='false'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument(
            'initial_joint_controller',
            default_value='joint_trajectory_controller',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ur_driver_launch),
            launch_arguments={
                'ur_type': LaunchConfiguration('ur_type'),
                'robot_ip': LaunchConfiguration('robot_ip'),
                'use_fake_hardware': LaunchConfiguration('use_fake_hardware'),
                'launch_rviz': LaunchConfiguration('launch_rviz'),
                'initial_joint_controller': LaunchConfiguration('initial_joint_controller'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gripper_launch),
            launch_arguments={
                'ip': LaunchConfiguration('gripper_ip'),
                'gripper': 'rg2ft',
            }.items(),
        ),
        Node(
            package='chess_robot',
            executable='imrec_node.py',
            name='chess_vision_node',
            output='screen',
        ),
        Node(
            package='chess_robot',
            executable='robot_controller',
            name='chess_robot_controller',
            output='screen',
        ),
    ])
