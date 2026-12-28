from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'driver_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('epos2_driver'), 'config', 'config.yaml',
            ]),
            description='Path to EPOS driver parameter YAML',
        ),
        DeclareLaunchArgument(
            'movebase_config',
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('epos2_driver'), 'launch', 'epos2_driver.launch.py',
            ])),
            launch_arguments={'config': LaunchConfiguration('driver_config')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('musashi_movebase'), 'launch', 'musashi_movebase.launch.py',
            ])),
            launch_arguments={
                'config': LaunchConfiguration('movebase_config'),
                'finger_config': LaunchConfiguration('finger_config'),
            }.items(),
        ),
    ])
