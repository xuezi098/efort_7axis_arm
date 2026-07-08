import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def remove_comments(text):
    """Strip XML comments so the URDF is clean for Gazebo."""
    return re.sub(r"<!--(.*?)-->", "", text, flags=re.DOTALL)


def replace_package_url(text):
    """Replace package:// URLs with absolute paths so Gazebo can resolve meshes."""
    def _replace(match):
        pkg = match.group(1)
        rest = match.group(2)
        try:
            pkg_share = get_package_share_directory(pkg)
            return pkg_share + rest
        except Exception:
            return match.group(0)
    return re.sub(r"package://(\w+)(/\S+)", _replace, text)


def generate_launch_description():
    pkg_share = get_package_share_directory("er210_7axis_gazebo")

    # Process XACRO to plain URDF
    xacro_file = os.path.join(pkg_share, "xacro", "gazebo_robot.xacro")
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    robot_desc = remove_comments(doc.toxml())
    # Replace package:// with absolute paths for Gazebo compatibility
    robot_desc = replace_package_url(robot_desc)

    # Gazebo needs GAZEBO_PLUGIN_PATH to find libgazebo_ros2_control.so
    gazebo_env = {"GAZEBO_PLUGIN_PATH": "/opt/ros/humble/lib"}
    plugin_path = os.environ.get("GAZEBO_PLUGIN_PATH", "")
    if plugin_path:
        gazebo_env["GAZEBO_PLUGIN_PATH"] += ":" + plugin_path

    # Gazebo — load world file with physics parameters
    world_file = os.path.join(pkg_share, "config", "empty.world")
    gazebo = ExecuteProcess(
        cmd=[
            "gazebo", "--verbose",
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
            world_file,
        ],
        output="screen",
        additional_env=gazebo_env,
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_desc,
             "use_sim_time": True,
             "publish_frequency": 15.0},
        ],
        output="screen",
    )

    # Spawn robot in Gazebo
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "conveyor_with_robot",
            "-topic", "robot_description",
        ],
        output="screen",
    )

    # Load controllers (controller_manager is embedded in Gazebo via plugin)
    load_jsb = ExecuteProcess(
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active",
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    load_controller = ExecuteProcess(
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active",
            "conveyor_with_robot_controller",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            gazebo,
            robot_state_publisher,
            spawn_entity,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=spawn_entity,
                    on_exit=[load_jsb],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=load_jsb,
                    on_exit=[load_controller],
                )
            ),
        ]
    )
