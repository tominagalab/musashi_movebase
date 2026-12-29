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
                FindPackageShare('musashi_movebase'), 'config', 'movebase.yaml',
            ]),
            description='Path to movebase parameter YAML',
        ),
        DeclareLaunchArgument(
            'finger_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('musashi_movebase'), 'config', 'active_finger.yaml',
            ]),
            description='Path to active finger parameter YAML',
        ),
        Node(
            package='musashi_movebase',
            executable='movebase',
            name='musashi_movebase',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
        Node(
            package='musashi_movebase',
            executable='active_finger',
            name='musashi_active_finger',
            output='screen',
            parameters=[LaunchConfiguration('finger_config')],
        ),
    ])
