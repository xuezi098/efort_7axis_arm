#!/usr/bin/env python3
"""
MoveIt 执行阶段实时碰撞监控节点
- 订阅 /joint_states 获取当前关节状态
- 调用 move_group 的 /get_state_validity 服务检测碰撞
- 碰撞时发送零速度轨迹紧急停止
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState


# 机器人配置
JOINT_NAMES = [
    "seventh_axis_joint",
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6",
]
GROUP_NAME = "belt_arm"


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__('collision_monitor')

        # 回调组
        self._callback_group = ReentrantCallbackGroup()

        # 订阅关节状态
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_callback, qos,
            callback_group=self._callback_group
        )

        # 服务客户端：检查状态有效性
        self._validity_client = self.create_client(
            GetStateValidity, '/get_state_validity',
            callback_group=self._callback_group
        )

        # Action 客户端：发送停止轨迹
        self._traj_client = ActionClient(
            self, FollowJointTrajectory,
            '/conveyor_with_robot_controller/follow_joint_trajectory',
            callback_group=self._callback_group
        )

        # 当前关节状态
        self._current_joints = None
        self._collision_count = 0
        self._last_stop_time = 0.0
        self._stopping = False

        # 定时检查（10Hz）
        self._timer = self.create_timer(0.1, self._check_collision,
                                        callback_group=self._callback_group)

        self.get_logger().info("碰撞监控节点已启动")
        self.get_logger().info(f"监控组: {GROUP_NAME}")

    def _joint_callback(self, msg):
        """接收关节状态"""
        self._current_joints = msg

    def _check_collision(self):
        """定时碰撞检测"""
        if self._current_joints is None or self._stopping:
            return

        # 等待服务可用
        if not self._validity_client.wait_for_service(timeout_sec=0.0):
            return

        # 构建 RobotState
        robot_state = RobotState()
        robot_state.joint_state = self._current_joints

        # 调用服务检查有效性
        request = GetStateValidity.Request()
        request.robot_state = robot_state
        request.group_name = GROUP_NAME

        try:
            future = self._validity_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.05)
            if future.done():
                response = future.result()
                if response and not response.valid:
                    self._collision_detected(response)
        except Exception as e:
            self.get_logger().warn(f"碰撞检测异常: {e}")

    def _collision_detected(self, response):
        """碰撞检测到后执行紧急停止"""
        now = self.get_clock().now().nanoseconds / 1e9

        # 防止频繁触发（至少间隔 3 秒）
        if now - self._last_stop_time < 3.0:
            return

        self._last_stop_time = now
        self._collision_count += 1

        # 打印碰撞信息
        contact_links = [c.link1_name + ' <-> ' + c.link2_name
                         for c in response.contacts[:5]]
        self.get_logger().warn(
            f"!!! 碰撞检测! 第 {self._collision_count} 次 "
            f"| 接触: {contact_links}"
        )

        # 发送零速度轨迹停止机械臂
        self._emergency_stop()

    def _emergency_stop(self):
        """发送零速度轨迹紧急停止"""
        if not self._traj_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("控制器 action 服务不可用，无法停止")
            return

        self._stopping = True

        # 构建停止轨迹：当前位置 + 零速度
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = list(self._current_joints.position)
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.accelerations = [0.0] * len(JOINT_NAMES)
        point.time_from_start = Duration(sec=0, nanosec=0)
        traj.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        self.get_logger().warn("正在紧急停止...")
        future = self._traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        if future.done():
            goal_handle = future.result()
            if goal_handle.accepted:
                self.get_logger().warn("紧急停止已执行")
            else:
                self.get_logger().warn("紧急停止被拒绝")
        else:
            self.get_logger().warn("紧急停止超时")

        # 延迟恢复检测
        self.create_timer(2.0, self._resume_monitoring)

    def _resume_monitoring(self):
        """恢复碰撞检测"""
        self._stopping = False
        self.get_logger().info("碰撞监控已恢复")


def main(args=None):
    rclpy.init(args=args)
    node = CollisionMonitor()
    executor = MultiThreadedExecutor(2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
