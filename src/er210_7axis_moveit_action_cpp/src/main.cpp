#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "er210_7axis_moveit_action_cpp/moveit_action_server.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<er210_7axis_moveit_action_cpp::MoveItActionServer>();
  node->init();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
