"""Master system launch template maintained by Role D.

Defaults to safe standby (auto_start:=false) and mock mode (use_mock:=true).
As teammates A (block_vision), B (block_localization), and C (robot_control)
complete their packages, replace the commented include sections below.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('stacking_manager')

    use_mock = LaunchConfiguration('use_mock')
    mode = LaunchConfiguration('mode')
    auto_start = LaunchConfiguration('auto_start')
    calibration_id = LaunchConfiguration('calibration_id')
    round_id = LaunchConfiguration('round_id')

    ld = LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='true', description='Use mock B+C environment'),
        DeclareLaunchArgument('scenario', default_value='normal', description='Mock scenario name'),
        DeclareLaunchArgument('mode', default_value='vision', description='vision or fixed'),
        DeclareLaunchArgument('auto_start', default_value='false', description='Keep false on real robot'),
        DeclareLaunchArgument('calibration_id', default_value='cal_v1'),
        DeclareLaunchArgument('round_id', default_value='R01'),
    ])

    # Mock B + C when use_mock:=true
    ld.add_action(
        Node(
            package='stacking_manager',
            executable='mock_env_node',
            name='mock_env_node',
            output='screen',
            condition=IfCondition(use_mock),
            parameters=[{
                'scenario': LaunchConfiguration('scenario'),
                'calibration_id': calibration_id,
            }],
        )
    )

    # TODO(A/B/C integration): when use_mock:=false, include A (block_vision),
    # B (block_localization), and C (robot_control) launch files here.

    # Role D scheduler (always started, defaults to INIT standby)
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'stacking_manager.launch.py')
            ),
            launch_arguments={
                'mode': mode,
                'auto_start': auto_start,
                'calibration_id': calibration_id,
                'round_id': round_id,
            }.items(),
        )
    )

    return ld
