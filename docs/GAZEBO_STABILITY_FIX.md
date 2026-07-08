# Gazebo 仿真稳定性修复文档

## 问题描述

模型在 Gazebo 仿真中无操作时会慢慢移动，y方向约0.09米/7分钟。

## 根本原因

1. **物理引擎参数未生效** - launch 文件没有加载 world 文件
2. **阻尼和摩擦力不足** - 无法有效抑制数值误差积累
3. **重力补偿不够** - joint_2 和 joint_3 的弹簧刚度不足

## 修改文件清单

1. `src/er210_7axis_gazebo/launch/gazebo.launch.py`
2. `src/er210_7axis_gazebo/config/empty.world`
3. `src/er210_7axis_gazebo/xacro/gazebo_robot.xacro`

---

## 修改 1: Launch 文件

**文件**: `src/er210_7axis_gazebo/launch/gazebo.launch.py`

### 修改内容

在 `generate_launch_description()` 函数中，添加 world 文件加载：

```python
def generate_launch_description():
    pkg_share = get_package_share_directory("er210_7axis_gazebo")

    # ... (前面的代码保持不变)

    # Gazebo — load world file with physics parameters
    world_file = os.path.join(pkg_share, "config", "empty.world")
    gazebo = ExecuteProcess(
        cmd=[
            "gazebo", "--verbose",
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
            world_file,  # 新增：加载物理引擎配置
        ],
        output="screen",
        additional_env=gazebo_env,
    )

    # ... (后面的代码保持不变)
```

### 修改原因

- 原来的 launch 文件没有指定 world 文件，导致 Gazebo 使用默认配置
- 默认配置的 ODE 物理引擎参数不适合此机器人
- 加载自定义 world 文件可以启用优化的物理参数

---

## 修改 2: 物理引擎参数

**文件**: `src/er210_7axis_gazebo/config/empty.world`

### 修改内容

```xml
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000.0</real_time_update_rate>
      <ode>
        <solver>
          <iters>200</iters>
          <sor>1.4</sor>
        </solver>
        <constraints>
          <cfm>0.0</cfm>
          <erp>0.2</erp>
          <contact_max_correcting_vel>100.0</contact_max_correcting_vel>
          <contact_surface_layer>0.001</contact_surface_layer>
        </constraints>
      </ode>
    </physics>

    <gravity>0 0 -9.81</gravity>

    <!-- Light -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- Ground plane -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.3 0.3 0.3 1</ambient>
            <diffuse>0.7 0.7 0.7 1</diffuse>
            <specular>0.01 0.01 0.01 1</specular>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
```

### 参数说明

| 参数 | 值 | 说明 |
|------|-----|------|
| `max_step_size` | 0.001 | 物理仿真步长（秒） |
| `real_time_factor` | 1.0 | 实时因子 |
| `real_time_update_rate` | 1000.0 | 更新频率（Hz） |
| `iters` | 200 | ODE 求解器迭代次数（默认100，增加提高精度） |
| `sor` | 1.4 | SOR 松弛因子 |
| `cfm` | 0.0 | 约束力混合参数 |
| `erp` | 0.2 | 误差减少参数 |
| `contact_max_correcting_vel` | 100.0 | 最大接触修正速度 |
| `contact_surface_layer` | 0.001 | 接触表面层厚度 |

### 修改原因

- 增加求解器迭代次数（100→200）提高仿真精度
- 优化接触参数减少数值误差积累
- 这些参数可以有效抑制关节漂移

---

## 修改 3: 关节物理参数

**文件**: `src/er210_7axis_gazebo/xacro/gazebo_robot.xacro`

### 修改内容

#### 3.1 关节阻尼和摩擦力增加

| 关节 | 原 damping | 新 damping | 原 friction | 新 friction |
|------|-----------|-----------|-------------|-------------|
| joint_1 | 80.0 | **120.0** | 150.0 | **200.0** |
| joint_2 | 60.0 | **100.0** | 100.0 | **150.0** |
| joint_3 | 40.0 | **80.0** | 80.0 | **120.0** |
| joint_4 | 20.0 | **40.0** | 30.0 | **60.0** |
| joint_5 | 15.0 | **30.0** | 20.0 | **40.0** |
| joint_6 | 8.0 | **15.0** | 10.0 | **20.0** |

#### 3.2 重力补偿弹簧刚度增加

| 关节 | 原 springStiffness | 新 springStiffness |
|------|-------------------|-------------------|
| joint_2 | 5000.0 | **6000.0** |
| joint_3 | 5000.0 | **6000.0** |

### 完整的 Gazebo 关节配置

```xml
<!-- 关节稳定性配置 -->
<gazebo reference="joint_1">
    <implicitSpringDamper>0</implicitSpringDamper>
    <damping>120.0</damping>
    <friction>200.0</friction>
</gazebo>

<gazebo reference="joint_2">
    <implicitSpringDamper>0</implicitSpringDamper>
    <springStiffness>6000.0</springStiffness>
    <springReference>0.0</springReference>
    <damping>100.0</damping>
    <friction>150.0</friction>
</gazebo>

<gazebo reference="joint_3">
    <implicitSpringDamper>0</implicitSpringDamper>
    <springStiffness>6000.0</springStiffness>
    <springReference>0.0</springReference>
    <damping>80.0</damping>
    <friction>120.0</friction>
</gazebo>

<gazebo reference="joint_4">
    <implicitSpringDamper>0</implicitSpringDamper>
    <damping>40.0</damping>
    <friction>60.0</friction>
</gazebo>

<gazebo reference="joint_5">
    <implicitSpringDamper>0</implicitSpringDamper>
    <damping>30.0</damping>
    <friction>40.0</friction>
</gazebo>

<gazebo reference="joint_6">
    <implicitSpringDamper>0</implicitSpringDamper>
    <damping>15.0</damping>
    <friction>20.0</friction>
</gazebo>
```

### 修改原因

- **阻尼 (damping)**: 阻止关节运动的力，增加阻尼可以更快地衰减关节速度
- **摩擦 (friction)**: 关节静止时的保持力，增加摩擦可以防止关节在小力作用下移动
- **弹簧刚度 (springStiffness)**: 重力补偿的力度，增加刚度可以更好地抵抗重力

---

## 重力负载分析

### Joint 2 (肩关节)

- 承受 link_3, link_4, link_5, link_6 的重量
- 总质量 ≈ 54.977 + 5.831 + 6.4213 + 0.52112 ≈ 67.75 kg
- 重力矩 ≈ 67.75 × 9.81 × 1.11 ≈ 738 N·m
- 新 springStiffness = 6000 N·m (安全系数 ≈ 8.1)

### Joint 3 (肘关节)

- 承受 link_4, link_5, link_6 的重量
- 总质量 ≈ 5.831 + 6.4213 + 0.52112 ≈ 12.77 kg
- 重力矩 ≈ 12.77 × 9.81 × 0.2 ≈ 25 N·m
- 新 springStiffness = 6000 N·m (安全系数 ≈ 240)

---

## 测试结果

- **修改前**: 模型在无操作时y方向移动约0.09米/7分钟
- **修改后**: 模型在5分钟内几乎没有漂移，移动可忽略

## 注意事项

1. 修改后需要重新编译：
   ```bash
   colcon build --packages-select er210_7axis_gazebo
   source install/setup.bash
   ```

2. 如果仍有轻微漂移，可以进一步增加阻尼和摩擦值

3. `implicitSpringDamper` 设置为 0 是为了避免与 ros2_control 冲突

4. 关节限位仍由 URDF 中的 `<limit>` 标签定义，不受此修改影响

---

## 参考资料

- Gazebo ODE Physics: http://gazebosim.org/tutorials?tut=ode_params
- ros2_control Gazebo System: https://control.ros.org/humble/doc/gazebo_ros2_control/doc/index.html
