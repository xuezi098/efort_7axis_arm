from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("conveyor_with_robot", package_name="er210_7axis_moveit_config").to_moveit_configs()
    return generate_move_group_launch(moveit_config)


generate_launch_description()