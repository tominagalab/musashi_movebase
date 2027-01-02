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
        Node(
            package='musashi_movebase',
            executable='movebase',
            name='musashi_movebase',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
