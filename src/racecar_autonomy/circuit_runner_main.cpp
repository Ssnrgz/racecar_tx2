#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "racecar_autonomy/circuit_runner_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<racecar_autonomy::CircuitRunnerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
