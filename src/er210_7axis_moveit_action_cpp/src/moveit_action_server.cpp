#include "er210_7axis_moveit_action_cpp/moveit_action_server.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <memory>
#include <thread>

namespace er210_7axis_moveit_action_cpp
{

const std::vector<std::string> MoveItActionServer::JOINT_NAMES = {
  "seventh_axis_joint",
  "joint_1",
  "joint_2",
  "joint_3",
  "joint_4",
  "joint_5",
  "joint_6",
};

MoveItActionServer::MoveItActionServer(const rclcpp::NodeOptions & options)
: Node("moveit_action_server_cpp", options)
{
  // Declare configurable action name (default: move_goal_cpp)
  this->declare_parameter<std::string>("action_name", "move_goal_cpp");

  // MoveGroupInterface and action server are initialized in init() after
  // shared_from_this() becomes available (called from main after construction).
}

void MoveItActionServer::init()
{
  // Initialize MoveGroupInterface (requires shared_from_this())
  move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
    shared_from_this(), GROUP_NAME);

  // Configure MoveIt
  move_group_->setPlannerId(PLANNER_ID);
  move_group_->setMaxVelocityScalingFactor(0.1);
  move_group_->setMaxAccelerationScalingFactor(0.1);

  // Read action name from parameter
  std::string action_name = this->get_parameter("action_name").as_string();

  // Create action server
  action_server_ = rclcpp_action::create_server<MoveGoal>(
    shared_from_this(),
    action_name,
    std::bind(&MoveItActionServer::handle_goal, this, std::placeholders::_1,
      std::placeholders::_2),
    std::bind(&MoveItActionServer::handle_cancel, this, std::placeholders::_1),
    std::bind(&MoveItActionServer::handle_accepted, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "MoveIt Action Server started: %s", action_name.c_str());
  RCLCPP_INFO(
    this->get_logger(), "Expected joint order: [seventh_axis_joint, joint_1..joint_6]");
}

rclcpp_action::GoalResponse MoveItActionServer::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const MoveGoal::Goal> /*goal*/)
{
  RCLCPP_INFO(this->get_logger(), "Received goal request");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MoveItActionServer::handle_cancel(
  const std::shared_ptr<GoalHandleMoveGoal> /*goal_handle*/)
{
  RCLCPP_INFO(this->get_logger(), "Received cancel request");
  move_group_->stop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MoveItActionServer::handle_accepted(
  const std::shared_ptr<GoalHandleMoveGoal> goal_handle)
{
  // Execute in a separate thread to avoid blocking the executor
  std::thread{std::bind(&MoveItActionServer::execute, this, std::placeholders::_1),
    goal_handle}.detach();
}

void MoveItActionServer::execute(const std::shared_ptr<GoalHandleMoveGoal> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Starting goal execution...");

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<MoveGoal::Feedback>();
  auto result = std::make_shared<MoveGoal::Result>();

  feedback->status_str = "Planning...";
  goal_handle->publish_feedback(feedback);

  // Set planner ID if provided
  if (!goal->planner_id.empty()) {
    move_group_->setPlannerId(goal->planner_id);
  }

  try {
    if (goal->goal.pose_type == 1) {
      // Joint-space goal
      if (goal->goal.pose.size() != 7) {
        result->plan_success = false;
        result->execute_success = false;
        result->message = "Joint goal requires 7 values, got " +
          std::to_string(goal->goal.pose.size());
        goal_handle->abort(result);
        return;
      }

      std::vector<double> joint_values(goal->goal.pose.begin(), goal->goal.pose.end());
      move_group_->setJointValueTarget(joint_values);

    } else {
      // Cartesian (task-space) goal
      if (goal->goal.pose.size() != 6) {
        result->plan_success = false;
        result->execute_success = false;
        result->message = "Cartesian goal requires 6 values (x,y,z,r,p,y), got " +
          std::to_string(goal->goal.pose.size());
        goal_handle->abort(result);
        return;
      }

      // Convert RPY to quaternion
      tf2::Quaternion q;
      q.setRPY(goal->goal.pose[3], goal->goal.pose[4], goal->goal.pose[5]);

      geometry_msgs::msg::Pose target_pose;
      target_pose.position.x = goal->goal.pose[0];
      target_pose.position.y = goal->goal.pose[1];
      target_pose.position.z = goal->goal.pose[2];
      target_pose.orientation = tf2::toMsg(q);

      move_group_->setPoseTarget(target_pose);
    }

    // Plan
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto plan_result = move_group_->plan(plan);

    if (plan_result == moveit::core::MoveItErrorCode::SUCCESS) {
      feedback->status_str = "Plan succeeded, executing...";
      goal_handle->publish_feedback(feedback);

      // Execute
      auto exec_result = move_group_->execute(plan);

      if (exec_result == moveit::core::MoveItErrorCode::SUCCESS) {
        result->plan_success = true;
        result->execute_success = true;
        result->message = "Execution succeeded";
        goal_handle->succeed(result);
      } else {
        result->plan_success = true;
        result->execute_success = false;
        result->message = "Execution failed with error code: " +
          std::to_string(exec_result.val);
        goal_handle->abort(result);
      }
    } else {
      result->plan_success = false;
      result->execute_success = false;
      result->message = "Planning failed with error code: " +
        std::to_string(plan_result.val);
      goal_handle->abort(result);
    }

  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Execution exception: %s", e.what());
    result->plan_success = false;
    result->execute_success = false;
    result->message = std::string(e.what());
    goal_handle->abort(result);
  }
}

}  // namespace er210_7axis_moveit_action_cpp
