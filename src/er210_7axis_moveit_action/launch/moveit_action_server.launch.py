from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # 1. 启动 Gazebo 仿真（先启动，发布 robot_description）
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('er210_7axis_gazebo'),
            '/launch/gazebo.launch.py'
        ])
    )

    # 2. MoveIt 配置 - 使用 Gazebo 的 robot_description
    moveit_config = (
        MoveItConfigsBuilder("conveyor_with_robot", package_name="er210_7axis_moveit_config")
        .robot_description(file_path="config/conveyor_with_robot.gazebo.xacro")
        .moveit_cpp(file_path="config/moveit_cpp.yaml")
        .to_moveit_configs()
    )

    # 3. 启动 MoveIt move_group（延迟启动，等待 Gazebo 准备好）
    move_group_node = TimerAction(
        period=10.0,  # 等待 10 秒让 Gazebo 完全启动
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

    # 4. 启动 Action Server（延迟启动，等待 MoveIt 准备好）
    action_server_node = TimerAction(
        period=25.0,  # 等待 25 秒让 MoveIt 完全启动
        actions=[
            Node(
                package='er210_7axis_moveit_action',
                executable='moveit_action_server.py',
                name='moveit_action_server',
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    # 5. 启动碰撞监控节点（延迟启动，等待 MoveIt 准备好）
    collision_monitor_node = TimerAction(
        period=15.0,  # 等待 move_group 启动
        actions=[
            Node(
                package='er210_7axis_moveit_action',
                executable='collision_monitor.py',
                name='collision_monitor',
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    return LaunchDescription([
        gazebo_launch,
        move_group_node,
        action_server_node,
        collision_monitor_node,
    ])
