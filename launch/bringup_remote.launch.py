from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                FindPackageShare('musashi_movebase'), 'config', 'dualsense.yaml',
            ]),
            description='Path to DualSense joystick and teleoperation parameters',
        ),
        Node(
            package='joy',
            executable='game_controller_node',
            name='game_controller',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
