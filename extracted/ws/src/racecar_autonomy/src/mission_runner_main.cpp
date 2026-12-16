#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "racecar_autonomy/mission_runner_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<racecar_autonomy::MissionRunnerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
