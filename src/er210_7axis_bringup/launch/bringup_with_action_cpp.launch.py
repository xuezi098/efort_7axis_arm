import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def remove_comments(text):
    return re.sub(r"<!--(.*?)-->", "", text, flags=re.DOTALL)


def replace_package_url(text):
    def _replace(match):
        pkg = match.group(1)
        rest = match.group(2)
        try:
            return get_package_share_directory(pkg) + rest
        except Exception:
            return match.group(0)
    return re.sub(r"package://(\w+)(/\S+)", _replace, text)


def generate_launch_description():
    pkg_share = get_package_share_directory("er210_7axis_gazebo")

    # Process XACRO to get robot_description for kinematics_server
    xacro_file = os.path.join(pkg_share, "xacro", "gazebo_robot.xacro")
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    robot_desc = replace_package_url(remove_comments(doc.toxml()))

    # Include moveit_action_server_cpp (provides Gazebo + MoveIt + C++ action server)
    moveit_action_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("er210_7axis_moveit_action_cpp"),
                "launch", "moveit_action_server.launch.py"
            )
        )
    )

    # Launch kinematics_server
    kinematics_server = Node(
        package="er210_7axis_kinematics_service",
        executable="kinematics_server.py",
        name="kinematics_server",
        parameters=[
            {"robot_description": robot_desc,
             "use_sim_time": True},
        ],
        output="screen",
    )

    return LaunchDescription([
        moveit_action_launch,
        kinematics_server,
    ])
