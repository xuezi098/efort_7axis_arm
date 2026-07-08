import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # 1. Start Gazebo simulation (publishes robot_description)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('er210_7axis_gazebo'),
            '/launch/gazebo.launch.py'
        ])
    )

    # 2. MoveIt config - uses Gazebo's robot_description
    moveit_config = (
        MoveItConfigsBuilder("conveyor_with_robot", package_name="er210_7axis_moveit_config")
        .robot_description(file_path="config/conveyor_with_robot.gazebo.xacro")
        .moveit_cpp(file_path="config/moveit_cpp.yaml")
        .to_moveit_configs()
    )

    # 3. Launch MoveIt move_group (delayed, waits for Gazebo)
    move_group_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[
                    moveit_config.to_dict(),
                    {'use_sim_time': True},
                    {'moveit_manage_controllers': True},
                    {'trajectory_execution.allowed_execution_duration_scaling': 1.2},
                    {'trajectory_execution.allowed_goal_duration_margin': 5.0},
                    {'trajectory_execution.allowed_start_tolerance': 0.01},
                ],
            )
        ]
    )

    # 4. Launch C++ Action Server (delayed, waits for MoveIt)
    action_server_node = TimerAction(
        period=25.0,
        actions=[
            Node(
                package='er210_7axis_moveit_action_cpp',
                executable='moveit_action_server',
                name='moveit_action_server_cpp',
                output='screen',
                parameters=[
                    moveit_config.to_dict(),
                    {'use_sim_time': True},
                    {'action_name': 'move_goal_cpp'},
                ]
            )
        ]
    )

    return LaunchDescription([
        gazebo_launch,
        move_group_node,
        action_server_node,
    ])
