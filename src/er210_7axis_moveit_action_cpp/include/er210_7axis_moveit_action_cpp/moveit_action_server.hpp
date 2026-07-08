#ifndef ER210_7AXIS_MOVEIT_ACTION_CPP__MOVEIT_ACTION_SERVER_HPP_
#define ER210_7AXIS_MOVEIT_ACTION_CPP__MOVEIT_ACTION_SERVER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "er210_7axis_kinematics_interfaces/action/move_goal.hpp"

namespace er210_7axis_moveit_action_cpp
{

class MoveItActionServer : public rclcpp::Node
{
public:
  using MoveGoal = er210_7axis_kinematics_interfaces::action::MoveGoal;
  using GoalHandleMoveGoal = rclcpp_action::ServerGoalHandle<MoveGoal>;

  explicit MoveItActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Call after construction (shared_from_this() required internally).
  void init();

private:
  // MoveIt group interface (initialized after construction)
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

  // Action server
  rclcpp_action::Server<MoveGoal>::SharedPtr action_server_;

  // Action server callbacks
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MoveGoal::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleMoveGoal> goal_handle);

  void handle_accepted(
    const std::shared_ptr<GoalHandleMoveGoal> goal_handle);

  void execute(const std::shared_ptr<GoalHandleMoveGoal> goal_handle);

  // Robot configuration
  static constexpr const char * GROUP_NAME = "belt_arm";
  static constexpr const char * BASE_LINK = "conveyor_base";
  static constexpr const char * END_EFFECTOR = "link_6";
  static constexpr const char * PLANNER_ID = "RRTConnectkConfigDefault";

  static const std::vector<std::string> JOINT_NAMES;
};

}  // namespace er210_7axis_moveit_action_cpp

#endif  // ER210_7AXIS_MOVEIT_ACTION_CPP__MOVEIT_ACTION_SERVER_HPP_
