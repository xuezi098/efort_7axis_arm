#!/bin/bash
# 清理 Gazebo 和 MoveIt 相关后台进程

echo "正在清理..."
pkill -9 -f gazebo 2>/dev/null
pkill -9 -f gzserver 2>/dev/null
pkill -9 -f gzclient 2>/dev/null
pkill -9 -f move_group 2>/dev/null
pkill -9 -f spawn_entity 2>/dev/null
pkill -9 -f kinematics_server 2>/dev/null
pkill -9 -f moveit_action_server 2>/dev/null
pkill -9 -f "ros2 launch" 2>/dev/null
sleep 1

# 检查残留
remain=$(ps aux | grep -E "gazebo|gzserver|gzclient|move_group|kinematics|moveit_action" | grep -v grep)
if [ -z "$remain" ]; then
    echo "清理完成，无残留进程"
else
    echo "以下进程仍在运行："
    echo "$remain"
fi
