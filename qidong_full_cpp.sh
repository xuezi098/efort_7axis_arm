#!/bin/bash
eval "$(/home/wangkuo/anaconda3/bin/conda shell.bash hook 2>/dev/null)"
conda activate ros_env
source install/setup.bash
ros2 launch er210_7axis_bringup bringup_with_action_cpp.launch.py
