#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Portable compatibility patch for jaka_ros2 on ROS 2 Humble + Gazebo Classic.

Usage:
  python3 scripts/fix_jaka_gazebo.py                    # defaults to <repo>/src/jaka_ros2/src
  python3 scripts/fix_jaka_gazebo.py /path/to/jaka_ros2/src
"""
import os
import shutil
import sys

DEFAULT_SRC = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "src", "jaka_ros2", "src")
)

DEMO_GAZEBO = '''from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_rsp_launch,
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_static_virtual_joint_tfs_launch,
    generate_spawn_controllers_launch,
)


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("{robot}", package_name="{pkg}")
        .robot_description(mappings={{"use_gazebo": "true"}})
        .to_moveit_configs()
    )

    ld = LaunchDescription()
    ld.add_action(SetParameter(name="use_sim_time", value=True))
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [get_package_share_directory("gazebo_ros"), "/launch/gazebo.launch.py"]
            )
        )
    )
    ld.add_action(generate_rsp_launch(moveit_config))
    ld.add_action(
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=["-topic", "robot_description", "-entity", "{robot}"],
            output="screen",
        )
    )
    ld.add_action(generate_move_group_launch(moveit_config))
    ld.add_action(generate_moveit_rviz_launch(moveit_config))
    ld.add_action(generate_static_virtual_joint_tfs_launch(moveit_config))
    ld.add_action(generate_spawn_controllers_launch(moveit_config))
    return ld
'''

GAZEBO_ONLY = '''from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("{robot}", package_name="{pkg}")
        .robot_description(mappings={{"use_gazebo": "true"}})
        .to_moveit_configs()
    )

    ld = LaunchDescription()
    ld.add_action(SetParameter(name="use_sim_time", value=True))
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [get_package_share_directory("gazebo_ros"), "/launch/gazebo.launch.py"]
            )
        )
    )
    ld.add_action(generate_rsp_launch(moveit_config))
    ld.add_action(
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=["-topic", "robot_description", "-entity", "{robot}"],
            output="screen",
        )
    )
    return ld
'''

GAZEBO_PLUGIN = '''
    <!-- Gazebo Classic ros2_control 插件 -->
    <xacro:if value="$(arg use_gazebo)">
        <gazebo>
            <plugin filename="libgazebo_ros2_control.so" name="gazebo_ros2_control">
                <parameters>$(find {pkg})/config/ros2_controllers.yaml</parameters>
            </plugin>
        </gazebo>
    </xacro:if>
</robot>'''

DEMO = '''from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_rsp_launch,
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_static_virtual_joint_tfs_launch,
)
import os


def generate_launch_description():
    use_sim = LaunchConfiguration("use_sim")
    moveit_config = MoveItConfigsBuilder("{robot}", package_name="{pkg}").to_moveit_configs()

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        "use_sim", default_value="true",
        description="true=RViz纯仿真(mock硬件); false=配合jaka_planner moveit_server连接真实机器人"))

    ld.add_action(generate_static_virtual_joint_tfs_launch(moveit_config))
    ld.add_action(generate_rsp_launch(moveit_config))
    ld.add_action(generate_move_group_launch(moveit_config))
    ld.add_action(generate_moveit_rviz_launch(moveit_config))

    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                os.path.join(
                    get_package_share_directory("{pkg}"), "config", "ros2_controllers.yaml"
                ),
            ],
            condition=IfCondition(use_sim),
        )
    )
    for controller in ("joint_state_broadcaster", "{robot}_controller"):
        ld.add_action(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller],
                condition=IfCondition(use_sim),
                output="screen",
            )
        )
    return ld
'''


def main() -> None:
    src = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_SRC
    if not os.path.isdir(src):
        raise SystemExit(f"jaka_ros2 src directory not found: {src}")

    pkgs = sorted(
        d for d in os.listdir(src)
        if d.endswith("_moveit_config") and os.path.isdir(os.path.join(src, d))
    )
    for pkg in pkgs:
        robot = pkg[:-len("_moveit_config")]
        cfg_dir = os.path.join(src, pkg, "config")
        launch_dir = os.path.join(src, pkg, "launch")

        rc = os.path.join(cfg_dir, f"{robot}.ros2_control.xacro")
        if os.path.exists(rc):
            if not os.path.exists(rc + ".bak"):
                shutil.copy2(rc, rc + ".bak")
            txt = open(rc, encoding="utf-8").read().replace(
                "ign_ros2_control/IgnitionSystem",
                "gazebo_ros2_control/GazeboSystem",
            )
            open(rc, "w", encoding="utf-8").write(txt)

        ux = os.path.join(cfg_dir, f"{robot}.urdf.xacro")
        if os.path.exists(ux):
            if not os.path.exists(ux + ".bak"):
                shutil.copy2(ux, ux + ".bak")
            txt = open(ux, encoding="utf-8").read()
            if "libgazebo_ros2_control" not in txt:
                txt = txt.replace("</robot>", GAZEBO_PLUGIN.format(pkg=pkg), 1)
                open(ux, "w", encoding="utf-8").write(txt)

        for name, tpl in (("demo_gazebo.launch.py", DEMO_GAZEBO),
                          ("gazebo.launch.py", GAZEBO_ONLY)):
            fp = os.path.join(launch_dir, name)
            if os.path.exists(fp) and not os.path.exists(fp + ".bak"):
                shutil.copy2(fp, fp + ".bak")
            open(fp, "w", encoding="utf-8").write(tpl.format(robot=robot, pkg=pkg))

        fp = os.path.join(launch_dir, "demo.launch.py")
        if os.path.exists(fp):
            if not os.path.exists(fp + ".bak"):
                shutil.copy2(fp, fp + ".bak")
            open(fp, "w", encoding="utf-8").write(DEMO.format(robot=robot, pkg=pkg))

        print("fixed", pkg)
    print("ALL DONE", len(pkgs))


if __name__ == "__main__":
    main()
