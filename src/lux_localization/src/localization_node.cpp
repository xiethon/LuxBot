#include <memory>

#include "lux_interfaces/msg/system_status.hpp"
#include "rclcpp/rclcpp.hpp"

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : Node("lux_localization_node")
  {
    lux_interfaces::msg::SystemStatus status;
    status.message = "stub";
    RCLCPP_INFO(
      this->get_logger(), "lux_localization_node initialized (%s).", status.message.c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
