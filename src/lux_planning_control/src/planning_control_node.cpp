#include <memory>

#include "lux_interfaces/msg/system_status.hpp"
#include "rclcpp/rclcpp.hpp"

class PlanningControlNode : public rclcpp::Node
{
public:
  PlanningControlNode()
  : Node("lux_planning_control_node")
  {
    lux_interfaces::msg::SystemStatus status;
    status.message = "stub";
    RCLCPP_INFO(
      this->get_logger(), "lux_planning_control_node initialized (%s).", status.message.c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlanningControlNode>());
  rclcpp::shutdown();
  return 0;
}
