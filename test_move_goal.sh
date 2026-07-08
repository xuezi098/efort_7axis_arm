#!/bin/bash
# 测试 MoveGoal Action 的脚本

source install/setup.bash

echo "========================================="
echo "测试 MoveGoal Action"
echo "========================================="

echo ""
echo "测试 1: 发送关节坐标目标（7 个关节：seventh_axis + joint_1~6）"
echo "目标: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]（零位）"
echo "-----------------------------------------"
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 1, pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

echo ""
echo "等待 5 秒..."
sleep 5

echo ""
echo "测试 2: 发送笛卡尔坐标目标 (x, y, z, roll, pitch, yaw)"
echo "目标: [1.0, 0.0, 2.0, 0.0, 0.0, 0.0]"
echo "-----------------------------------------"
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 2, pose: [1.0, 0.0, 2.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

echo ""
echo "========================================="
echo "测试完成"
echo "========================================="
