#include "controller_manager.h"
#include "utilities/common_types.h"
#include "utilities/params_loader.h"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>(
    "controller_manager_node",
    rclcpp::NodeOptions()
      .allow_undeclared_parameters(true)
      .automatically_declare_parameters_from_overrides(true)
  );
  RCLCPP_INFO(node->get_logger(), "Controller manager created");

  utilities::AllParams params = utilities::loadParamsFromROS2(node.get());
  RCLCPP_INFO(node->get_logger(), "Parameters loaded from ROS2 parameter server");

  ctrl_manager::ControllerManager controller_manager(node, params);
  RCLCPP_INFO(node->get_logger(), "controller_manager instantiated");

  rclcpp::spin(node);

  controller_manager.stop();
  RCLCPP_INFO(node->get_logger(), "Controller manager stopped");

  rclcpp::shutdown();
  return 0;
}
