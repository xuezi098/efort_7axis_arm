# 碰撞检测功能指南

## 当前已有的基础

| 组件 | 状态 | 说明 |
|------|------|------|
| URDF collision 标签 | ✅ 已有 | 每个 link 都定义了 `<collision>` 几何体 |
| SRDF 碰撞对禁用 | ✅ 已有 | `disable_collisions` 定义了相邻 link 不检测 |
| MoveIt planning_scene | ✅ 已配置 | `publish_planning_scene: true` |
| Octomap | ❌ 未配置 | `No 3D sensor plugin(s) defined` |

## 需要的条件

### 1. 环境感知（检测与外部物体碰撞）

- 添加 3D 传感器（深度相机/激光雷达）到 Gazebo 模型
- 配置 `moveit_sensor_manager` 和 octomap 插件
- 在 `moveit_cpp.yaml` 中添加传感器配置

### 2. 自碰撞检测（机械臂自身各 link 间碰撞）

- MoveIt 已支持，通过 SRDF 中的 `disable_collisions` 控制哪些 link 对需要检测
- 当前配置已合理（相邻 link 禁用，其余检测）

### 3. 碰撞约束用于运动规划

- 在运动目标中添加 `collision_constraints`
- MoveIt 会在规划时自动避障

### 4. 运行时碰撞检测（独立于 MoveIt）

- 使用 `moveit_ros_planning` 的 `PlanningSceneMonitor`
- 或使用 `moveit_core` 的 `CollisionRobot`/`CollisionWorld` API

## 最简方案：添加 Gazebo 碰撞检测

如果只需要在 Gazebo 中检测碰撞（不经过 MoveIt），需要：

1. **Gazebo 模型中已有 collision 几何体** ✅（已满足）
2. **添加接触传感器插件**到 URDF/xacro
3. **订阅 Gazebo 的 contact topic** 获取碰撞信息
