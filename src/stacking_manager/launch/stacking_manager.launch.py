"""Launch file for Role D stacking_manager_node (supports vision & fixed modes)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('stacking_manager')
    default_params = os.path.join(pkg_share, 'config', 'stacking_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to stacking_manager YAML config file',
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='vision',
            description='vision (use /blocks/scene) or fixed (Stage 2 fixed-point mode)',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='false',
            description='Safety default false (standby in INIT); set true to start automatically',
        ),
        DeclareLaunchArgument(
            'round_id',
            default_value='R01',
            description='Round identifier prefix for attempt_id and CSV logs',
        ),
        DeclareLaunchArgument(
            'calibration_id',
            default_value='cal_v1',
            description='Expected calibration_id matching B and C',
        ),
        Node(
            package='stacking_manager',
            executable='stacking_manager_node',
            name='stacking_manager',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'mode': LaunchConfiguration('mode'),
                    'auto_start': LaunchConfiguration('auto_start'),
                    'round_id': LaunchConfiguration('round_id'),
                    'calibration_id': LaunchConfiguration('calibration_id'),
                },
            ],
        ),
    ])
