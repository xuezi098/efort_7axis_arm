# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

ROS2 Humble colcon workspace for simulating and controlling an **ER210 7-axis industrial robot arm** (6-DOF serial manipulator + prismatic linear rail). The project provides Gazebo simulation, custom FK/IK kinematics services via PyKDL, and MoveIt2 motion planning configuration.

## Build Commands

```bash
# Build all packages
colcon build

# Build specific package
colcon build --packages-select er210_7axis_kinematics_service

# Source workspace after build
source install/setup.bash
```

## Launch Commands

```bash
# Full system (Gazebo + kinematics service)
ros2 launch er210_7axis_bringup bringup.launch.py

# Or using the convenience script
./qidong.sh

# Gazebo only
ros2 launch er210_7axis_gazebo gazebo.launch.py

# MoveIt demo (offline planning, no Gazebo)
ros2 launch er210_7axis_moveit_config demo.launch.py

# MoveIt action server (with MoveIt)
ros2 launch er210_7axis_moveit_action moveit_action_server.launch.py
```

## Runtime Commands

```bash
# Query current joint states
ros2 topic echo /joint_states --once

# Send joint trajectory
ros2 topic pub -1 /conveyor_with_robot_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [seventh_axis_joint, joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 3, nanosec: 0}}]}"

# Forward Kinematics service call
ros2 service call /kinematics_server/get_fk er210_7axis_kinematics_interfaces/srv/GetFK \
  "{joint_positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# Inverse Kinematics service call
ros2 service call /kinematics_server/get_ik er210_7axis_kinematics_interfaces/srv/GetIK \
  "{position: [1.813, 0.0, 2.304], rpy: [0.0, -1.57, 3.14], seed: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# Get current position (joint + Cartesian)
ros2 service call /kinematics_server/get_current_position er210_7axis_kinematics_interfaces/srv/CurrentPosition

# MoveIt action - Joint target (7 joints: seventh_axis + joint_1~6)
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 1, pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

# MoveIt action - Cartesian target (x, y, z, roll, pitch, yaw)
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 2, pose: [1.0, 0.0, 2.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

# Test script (runs both tests automatically)
./test_move_goal.sh
```

## Architecture

### Package Structure

```
src/
├── er210_7axis_decription/           # URDF model + STL meshes (note: typo in name)
├── er210_7axis_gazebo/               # Gazebo simulation + ros2_control
├── er210_7axis_kinematics_interfaces/ # Service/Action definitions (GetFK.srv, GetIK.srv, CurrentPosition.srv, MoveGoal.action)
├── er210_7axis_kinematics_service/   # FK/IK service implementation using PyKDL
├── er210_7axis_moveit_action/        # MoveIt action server implementation
├── er210_7axis_moveit_config/        # MoveIt2 configuration
└── er210_7axis_bringup/              # Combined launch meta-package
```

### Dependency Chain

```
er210_7axis_decription (URDF/meshes)
        ↑
er210_7axis_gazebo (simulation)
        ↑
er210_7axis_bringup (combined launch)

er210_7axis_kinematics_interfaces (service definitions, standalone)
        ↑
er210_7axis_kinematics_service (implementation, depends on interfaces)

er210_7axis_moveit_config (standalone, depends on decription)
```

### Robot Kinematic Chain

- **Seventh axis**: Prismatic joint (X-axis, range ±5.9m) on linear rail
- **6-DOF arm**: joints 1-6 (all revolute, Z-axis) from `base_link` to `link_6`
- **Joint order**: `[seventh_axis_joint, joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]`

### Kinematics Service Design

The `kinematics_server` node handles the 7th axis separately from the KDL chain:
- KDL chain: `base_link` → `link_6` (6-DOF only)
- Seventh axis: Pure X-translation offset applied before/after FK/IK computation
- `BASE_OFFSET_Z = 0.32m` (slider height + robot_base_joint offset)

### Gazebo Controllers

- `conveyor_with_robot_controller`: JointTrajectoryController (7 joints)
- `joint_state_broadcaster`: Publishes `/joint_states`

### MoveIt Configuration

- Planning group: `belt_arm` (all 7 joints)
- Kinematics plugin: KDL
- Named states: `forword`, `back` (defined in SRDF)
- Uses `FakeSystem` hardware (demo mode only, not connected to Gazebo)

## Key Implementation Details

- **IK multi-seed fallback**: If primary seed fails, tries 6 alternative seeds
- **Gravity compensation**: Gazebo xacro includes spring stiffness/damping for joints 2 and 3
- **Joint limits**: Hardcoded in `kinematics_server.py` (JOINT_MIN/JOINT_MAX arrays)
- **PyKDL workaround**: Joint origin embedded in `f_tip` frame to handle PyKDL behavior where `Segment::pose()` ignores Joint origin

## Debugging

```bash
# Test KDL chain construction offline
ros2 run er210_7axis_kinematics_service debug_chain.py

# Check controller status
ros2 control list_controllers

# View TF tree
ros2 run tf2_tools view_frames
```
