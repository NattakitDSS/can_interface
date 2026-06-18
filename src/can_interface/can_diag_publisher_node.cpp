#include <can_interface/can_diag_publisher.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<paravan::ParavanDiagPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
