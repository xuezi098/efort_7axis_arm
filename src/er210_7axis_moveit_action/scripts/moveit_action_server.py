#!/usr/bin/env python3
"""MoveIt action server for ER210 7-axis arm using pymoveit2."""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from threading import Thread

from er210_7axis_kinematics_interfaces.action import MoveGoal
from er210_7axis_kinematics_interfaces.msg import Position

from pymoveit2 import MoveIt2, MoveIt2State
from tf_transformations import quaternion_from_euler


# ER210 7-axis robot configuration
# MoveIt 期望的关节顺序
JOINT_NAMES = [
    "seventh_axis_joint",
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6",
]
BASE_LINK_NAME = "conveyor_base"
END_EFFECTOR_NAME = "link_6"
GROUP_NAME = "belt_arm"


class MoveItActionServer(Node):
    def __init__(self):
        super().__init__('moveit_action_server')

        # Create callback group for parallel execution
        self._callback_group = ReentrantCallbackGroup()

        # Create MoveIt2 interface
        self._moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=BASE_LINK_NAME,
            end_effector_name=END_EFFECTOR_NAME,
            group_name=GROUP_NAME,
            callback_group=self._callback_group,
        )

        # Set default planner
        self._moveit2.planner_id = "RRTConnectkConfigDefault"

        # Scale down velocity and acceleration
        self._moveit2.max_velocity = 0.1
        self._moveit2.max_acceleration = 0.1

        # Spin the node in background thread
        self._executor = MultiThreadedExecutor(2)
        self._executor.add_node(self)
        self._executor_thread = Thread(target=self._executor.spin, daemon=True, args=())
        self._executor_thread.start()

        # Wait for MoveIt2 to initialize
        self.create_rate(1.0).sleep()

        # Create action server
        self._action_server = ActionServer(
            self,
            MoveGoal,
            'move_goal',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        self.get_logger().info("MoveIt Action Server 已启动: move_goal")
        self.get_logger().info(f"期望关节顺序: {JOINT_NAMES}")

    def goal_callback(self, goal_request):
        """接受或拒绝目标请求"""
        self.get_logger().info("收到目标请求")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """处理取消请求"""
        self.get_logger().info("收到取消请求")
        self._moveit2.cancel_execution()
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        """执行目标"""
        self.get_logger().info("开始执行目标...")

        # 发送初始反馈
        feedback = MoveGoal.Feedback()
        feedback.status_str = "正在规划..."
        goal_handle.publish_feedback(feedback)

        # 获取目标位置
        position = goal_handle.request.goal
        planner_id = goal_handle.request.planner_id
        pipeline_id = goal_handle.request.pipeline_id

        # 设置规划器
        if planner_id:
            self._moveit2.planner_id = planner_id

        # 根据坐标类型设置目标
        try:
            if position.pose_type == 1:  # 关节坐标
                self.get_logger().info(f"关节目标: {position.pose}")
                if len(position.pose) != 7:
                    goal_handle.abort()
                    result = MoveGoal.Result()
                    result.plan_success = False
                    result.execute_success = False
                    result.message = f"关节坐标需要7个值，收到{len(position.pose)}个"
                    return result

                # Move to joint configuration
                self._moveit2.move_to_configuration(position.pose)

            else:  # 笛卡尔坐标
                self.get_logger().info(f"笛卡尔目标: {position.pose}")
                if len(position.pose) != 6:
                    goal_handle.abort()
                    result = MoveGoal.Result()
                    result.plan_success = False
                    result.execute_success = False
                    result.message = f"笛卡尔坐标需要6个值(x,y,z,r,p,y)，收到{len(position.pose)}个"
                    return result

                # Convert RPY to quaternion
                q = quaternion_from_euler(
                    position.pose[3],
                    position.pose[4],
                    position.pose[5]
                )

                # Move to pose
                self._moveit2.move_to_pose(
                    position=[position.pose[0], position.pose[1], position.pose[2]],
                    quat_xyzw=[q[0], q[1], q[2], q[3]],
                    cartesian=False,
                )

            # 规划成功
            feedback.status_str = "规划成功，正在执行..."
            goal_handle.publish_feedback(feedback)

            # 等待执行完成
            self.get_logger().info("等待执行完成...")
            executed = self._moveit2.wait_until_executed()

            # 检查是否真的执行了
            state = self._moveit2.query_state()
            self.get_logger().info(f"执行状态: {state}, wait_result={executed}")

            if not executed:
                self.get_logger().warn("运动未执行（规划可能失败）")
                goal_handle.abort()
                result = MoveGoal.Result()
                result.plan_success = True
                result.execute_success = False
                result.message = "规划失败，无法执行"
                return result

            if state == MoveIt2State.EXECUTING or state == MoveIt2State.IDLE:
                # 执行成功
                self.get_logger().info("执行成功")
                goal_handle.succeed()
                result = MoveGoal.Result()
                result.plan_success = True
                result.execute_success = True
                result.message = "执行成功"
                return result
            else:
                # 执行失败
                self.get_logger().warn(f"执行失败: {state}")
                goal_handle.abort()
                result = MoveGoal.Result()
                result.plan_success = True
                result.execute_success = False
                result.message = f"执行失败: {state}"
                return result

        except Exception as e:
            self.get_logger().error(f"执行异常: {e}")
            goal_handle.abort()
            result = MoveGoal.Result()
            result.plan_success = False
            result.execute_success = False
            result.message = str(e)
            return result


def main(args=None):
    rclpy.init(args=args)
    server = MoveItActionServer()
    try:
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        server.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
