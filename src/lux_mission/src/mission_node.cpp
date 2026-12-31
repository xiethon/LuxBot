#include <memory>

#include "lux_interfaces/msg/system_status.hpp"
#include "rclcpp/rclcpp.hpp"

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : Node("lux_mission_node")
  {
    lux_interfaces::msg::SystemStatus status;
    status.message = "stub";
    RCLCPP_INFO(this->get_logger(), "lux_mission_node initialized (%s).", status.message.c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
