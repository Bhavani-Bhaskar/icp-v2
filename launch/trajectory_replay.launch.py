"""Launch a bundled ICP/reference trajectory at adjustable playback speed."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Declare dataset and speed flags and start the viewer."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'dataset',
            default_value='1',
            choices=['1', '2'],
            description='Bundled final-release ICP trajectory.',
        ),
        DeclareLaunchArgument(
            'speed',
            default_value='1.0',
            description='Positive playback multiplier such as 1, 2, or 5.',
        ),
        DeclareLaunchArgument(
            'reference',
            default_value='auto',
            description='Reference /odom CSV, or auto for the selected dataset.',
        ),
        Node(
            package='icp',
            executable='trajectory_viewer',
            name='icp_trajectory_replay',
            output='screen',
            arguments=[
                '--dataset', LaunchConfiguration('dataset'),
                '--speed', LaunchConfiguration('speed'),
                '--reference', LaunchConfiguration('reference'),
            ],
        ),
    ])
