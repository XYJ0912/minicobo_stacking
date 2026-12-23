"""Stage 1 offline simulation launch: Mock B+C + Role D stacking_manager."""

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
            'scenario',
            default_value='normal',
            description='Mock scenario: normal | no_pick_then_ok | dropped | occlusion | unstable_stack',
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='vision',
            description='vision or fixed',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='false',
            description='false=standby in INIT; true=auto start once mock is ready',
        ),
        DeclareLaunchArgument(
            'round_id',
            default_value='R01',
            description='Round identifier',
        ),
        DeclareLaunchArgument(
            'calibration_id',
            default_value='cal_v1',
            description='Shared calibration_id',
        ),
        Node(
            package='stacking_manager',
            executable='mock_env_node',
            name='mock_env_node',
            output='screen',
            parameters=[{
                'scenario': LaunchConfiguration('scenario'),
                'calibration_id': LaunchConfiguration('calibration_id'),
            }],
        ),
        Node(
            package='stacking_manager',
            executable='stacking_manager_node',
            name='stacking_manager',
            output='screen',
            parameters=[
                default_params,
                {
                    'mode': LaunchConfiguration('mode'),
                    'auto_start': LaunchConfiguration('auto_start'),
                    'round_id': LaunchConfiguration('round_id'),
                    'calibration_id': LaunchConfiguration('calibration_id'),
                },
            ],
        ),
    ])
