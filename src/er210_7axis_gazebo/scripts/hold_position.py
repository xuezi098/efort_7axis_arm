#!/usr/bin/env python3
"""Send a single-point trajectory to hold the arm at zero position, then exit."""
import time
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    "seventh_axis_joint",
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6",
]


class HoldPositionNode(Node):
    def __init__(self):
        super().__init__("hold_position_node")
        topic = "/conveyor_with_robot_controller/joint_trajectory"
        self.pub = self.create_publisher(JointTrajectory, topic, 10)
        self.count = 0
        self.timer = self.create_timer(0.2, self.publish_hold)

    def publish_hold(self):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [0.0] * 7
        point.velocities = [0.0] * 7
        point.time_from_start.sec = 1
        msg.points = [point]
        self.pub.publish(msg)
        self.count += 1
        self.get_logger().info(
            f"Published hold trajectory (#{self.count}), exiting."
        )
        raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(HoldPositionNode())
    except SystemExit:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
