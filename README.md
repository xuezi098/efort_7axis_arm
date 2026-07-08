# ER210 七轴机械臂 ROS2 仿真项目

# ER210 7-Axis Robot Arm ROS2 Simulation Project

[English](#english) | [中文](#中文)

---

## English

### Overview

This is a ROS2 Humble colcon workspace for simulating and controlling an **ER210 7-axis industrial robot arm**. The system consists of a 6-DOF serial manipulator mounted on a prismatic linear rail (seventh axis), providing extended workspace coverage for industrial applications.

### Features

- **Gazebo Simulation**: Full physics simulation with ros2_control integration
- **FK/IK Kinematics Services**: Custom Forward and Inverse Kinematics using PyKDL
- **MoveIt2 Integration**: Motion planning configuration with KDL kinematics solver
- **MoveIt Action Server**: Action-based interface for joint and Cartesian targets
- **Gravity Compensation**: Spring stiffness/damping tuning for joints 2 and 3
- **Multi-seed IK Solver**: Automatic fallback to alternative seeds for robust IK solutions

### Prerequisites

- ROS2 Humble
- Gazebo (gazebo_ros2_control)
- MoveIt2
- PyKDL (python3-pykdl)

### Installation

```bash
# Create workspace
mkdir -p ~/er210_ws/src
cd ~/er210_ws/src

# Clone repository
git clone <repository-url> efort_7axis_arm

# Install dependencies
cd ~/er210_ws
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build

# Source workspace
source install/setup.bash
```

### Package Structure

```
src/
├── er210_7axis_decription/           # URDF model + STL meshes
├── er210_7axis_gazebo/               # Gazebo simulation + ros2_control
├── er210_7axis_kinematics_interfaces/ # Service/Action definitions (GetFK.srv, GetIK.srv, CurrentPosition.srv, MoveGoal.action)
├── er210_7axis_kinematics_service/   # FK/IK service implementation using PyKDL
├── er210_7axis_moveit_config/        # MoveIt2 configuration
├── er210_7axis_moveit_action/        # MoveIt action server implementation
└── er210_7axis_bringup/              # Combined launch meta-package
```

### Usage

#### Launch Simulation

```bash
# Full system (Gazebo + kinematics service)
ros2 launch er210_7axis_bringup bringup.launch.py

# Or using convenience script
./qidong.sh

# Gazebo only
ros2 launch er210_7axis_gazebo gazebo.launch.py

# MoveIt demo (offline planning, no Gazebo)
ros2 launch er210_7axis_moveit_config demo.launch.py

# MoveIt action server (with MoveIt)
ros2 launch er210_7axis_moveit_action moveit_action_server.launch.py
```

#### Control Commands

```bash
# Query current joint states
ros2 topic echo /joint_states --once

# Send joint trajectory (7 joints: seventh_axis + joint_1~6)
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

### Robot Specifications

| Parameter | Value |
|-----------|-------|
| Degrees of Freedom | 7 (1 prismatic + 6 revolute) |
| Seventh Axis Range | ±5.9 meters |
| Arm Joints Range | See joint_limits.yaml |
| End-Effector | link_6 (flange) |
| Control Interface | ros2_control (GazeboSystem) |

### Kinematics Service

The kinematics service provides custom FK/IK computation:

- **FK Solver**: `ChainFkSolverPos_recursive` (KDL)
- **IK Solver**: `ChainIkSolverPos_NR_JL` (Newton-Raphson with joint limits)
- **Multi-seed Fallback**: 6 alternative seeds for robust IK solutions
- **Coordinate Frame**: Results in `conveyor_base` frame

### Debugging

```bash
# Test KDL chain construction offline
ros2 run er210_7axis_kinematics_service debug_chain.py

# Check controller status
ros2 control list_controllers

# View TF tree
ros2 run tf2_tools view_frames
```

### License

BSD License

### Author

wangkuo

---

## 中文

### 项目概述

这是一个 ROS2 Humble colcon 工作空间，用于仿真和控制 **ER210 七轴工业机械臂**。系统由一个安装在棱柱形线性导轨（第七轴）上的六自由度串联机械臂组成，为工业应用提供扩展的工作空间覆盖。

### 功能特点

- **Gazebo 仿真**：集成 ros2_control 的完整物理仿真
- **FK/IK 运动学服务**：使用 PyKDL 实现的正运动学和逆运动学服务
- **MoveIt2 集成**：配置 KDL 运动学求解器的运动规划
- **MoveIt 动作服务器**：基于 Action 的关节和笛卡尔目标接口
- **重力补偿**：关节 2 和 3 的弹簧刚度/阻尼调优
- **多种子 IK 求解器**：自动回退到备选种子，提高 IK 求解成功率

### 环境要求

- ROS2 Humble
- Gazebo (gazebo_ros2_control)
- MoveIt2
- PyKDL (python3-pykdl)

### 安装步骤

```bash
# 创建工作空间
mkdir -p ~/er210_ws/src
cd ~/er210_ws/src

# 克隆仓库
git clone <repository-url> efort_7axis_arm

# 安装依赖
cd ~/er210_ws
rosdep install --from-paths src --ignore-src -r -y

# 构建
colcon build

# 配置环境
source install/setup.bash
```

### 包结构

```
src/
├── er210_7axis_decription/           # URDF 模型 + STL 网格文件
├── er210_7axis_gazebo/               # Gazebo 仿真 + ros2_control
├── er210_7axis_kinematics_interfaces/ # 服务/动作定义 (GetFK.srv, GetIK.srv, CurrentPosition.srv, MoveGoal.action)
├── er210_7axis_kinematics_service/   # 使用 PyKDL 的 FK/IK 服务实现
├── er210_7axis_moveit_config/        # MoveIt2 配置
├── er210_7axis_moveit_action/        # MoveIt 动作服务器实现
└── er210_7axis_bringup/              # 组合启动元包
```

### 使用方法

#### 启动仿真

```bash
# 完整系统（Gazebo + 运动学服务）
ros2 launch er210_7axis_bringup bringup.launch.py

# 或使用便捷脚本
./qidong.sh

# 仅启动 Gazebo
ros2 launch er210_7axis_gazebo gazebo.launch.py

# MoveIt 演示（离线规划，无 Gazebo）
ros2 launch er210_7axis_moveit_config demo.launch.py

# MoveIt 动作服务器（配合 MoveIt）
ros2 launch er210_7axis_moveit_action moveit_action_server.launch.py
```

#### 控制命令

```bash
# 查询当前关节状态
ros2 topic echo /joint_states --once

# 发送关节轨迹（7 个关节：第七轴 + joint_1~6）
ros2 topic pub -1 /conveyor_with_robot_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [seventh_axis_joint, joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 3, nanosec: 0}}]}"

# 正运动学服务调用
ros2 service call /kinematics_server/get_fk er210_7axis_kinematics_interfaces/srv/GetFK \
  "{joint_positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# 逆运动学服务调用
ros2 service call /kinematics_server/get_ik er210_7axis_kinematics_interfaces/srv/GetIK \
  "{position: [1.813, 0.0, 2.304], rpy: [0.0, -1.57, 3.14], seed: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# 获取当前位置（关节坐标 + 笛卡尔坐标）
ros2 service call /kinematics_server/get_current_position er210_7axis_kinematics_interfaces/srv/CurrentPosition

# MoveIt 动作 - 关节目标（7 个关节：第七轴 + joint_1~6）
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 1, pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

# MoveIt 动作 - 笛卡尔目标 (x, y, z, roll, pitch, yaw)
ros2 action send_goal /move_goal er210_7axis_kinematics_interfaces/action/MoveGoal \
  "{goal: {pose_type: 2, pose: [1.0, 0.0, 2.0, 0.0, 0.0, 0.0]}, planner_id: '', pipeline_id: ''}"

# 测试脚本（自动运行两个测试）
./test_move_goal.sh
```

### 机器人参数

| 参数 | 值 |
|------|-----|
| 自由度 | 7（1 个棱柱形 + 6 个旋转） |
| 第七轴范围 | ±5.9 米 |
| 手臂关节范围 | 参见 joint_limits.yaml |
| 末端执行器 | link_6（法兰盘） |
| 控制接口 | ros2_control (GazeboSystem) |

### 运动学服务

运动学服务提供自定义的 FK/IK 计算：

- **FK 求解器**：`ChainFkSolverPos_recursive` (KDL)
- **IK 求解器**：`ChainIkSolverPos_NR_JL`（带关节限制的牛顿-拉夫森法）
- **多种子回退**：6 个备选种子，提高 IK 求解成功率
- **坐标系**：结果在 `conveyor_base` 坐标系中

### 调试工具

```bash
# 离线测试 KDL 链构建
ros2 run er210_7axis_kinematics_service debug_chain.py

# 检查控制器状态
ros2 control list_controllers

# 查看 TF 树
ros2 run tf2_tools view_frames
```

### 许可证

BSD 许可证

### 作者

wangkuo

---

## 关键实现细节 / Key Implementation Details

### MoveIt 动作服务器 / MoveIt Action Server

动作服务器通过 `MoveGoal.action` 提供两种目标模式：
- `pose_type: 1` — 关节目标（7 个关节值）
- `pose_type: 2` — 笛卡尔目标（x, y, z, roll, pitch, yaw）

规划组：`belt_arm`（全部 7 个关节），使用 KDL 运动学插件。

The action server provides two target modes via `MoveGoal.action`:
- `pose_type: 1` — Joint target (7 joint values)
- `pose_type: 2` — Cartesian target (x, y, z, roll, pitch, yaw)

Planning group: `belt_arm` (all 7 joints), using KDL kinematics plugin.

### 运动学链设计 / Kinematic Chain Design

第七轴（棱柱形关节）与 KDL 链分离处理：
- KDL 链：`base_link` → `link_6`（仅 6 自由度手臂）
- 第七轴：在 FK/IK 计算前后应用纯 X 方向平移偏移
- `BASE_OFFSET_Z = 0.32m`（滑块高度 + robot_base_joint 偏移）

The seventh axis (prismatic joint) is handled separately from the KDL chain:
- KDL chain: `base_link` → `link_6` (6-DOF arm only)
- Seventh axis: Pure X-translation offset applied before/after FK/IK computation
- `BASE_OFFSET_Z = 0.32m` (slider height + robot_base_joint offset)

### PyKDL 变通方案 / PyKDL Workaround

由于 PyKDL 的 `Segment::pose()` 会忽略 Joint 的原点参数，我们将 URDF 原点平移嵌入到 `f_tip` 帧中。

Due to PyKDL's `Segment::pose()` ignoring the Joint origin parameter, we embed the URDF origin translation into the `f_tip` frame.

### 重力补偿 / Gravity Compensation

Gazebo xacro 文件中包含关节 2 和 3 的弹簧刚度和阻尼参数，用于模拟机械臂的重力平衡机构。

The Gazebo xacro file includes spring stiffness and damping parameters for joints 2 and 3, simulating the arm's gravity compensation mechanism.
