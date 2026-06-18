#include <can_interface/can_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<paravan::Paravan_reportPub>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
