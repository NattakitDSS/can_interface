#pragma once

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>

#include <paravan_msgs/msg/gas_brake_cmd.hpp>
#include <paravan_msgs/msg/gas_brake_err_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_init_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_motor_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_rpt.hpp>
#include <paravan_msgs/msg/shutdown_cmd.hpp>
#include <paravan_msgs/msg/steering_cmd.hpp>
#include <paravan_msgs/msg/steering_err_rpt.hpp>
#include <paravan_msgs/msg/steering_init_rpt.hpp>
#include <paravan_msgs/msg/steering_motor_rpt.hpp>
#include <paravan_msgs/msg/steering_rpt.hpp>
#include <paravan_msgs/msg/system_cmd.hpp>
#include <paravan_msgs/msg/system_rpt.hpp>
#include <paravan_msgs/msg/throttle_rpt.hpp>
#include <paravan_msgs/msg/throttle_sensor_rpt.hpp>
#include <paravan_msgs/msg/vehicle_rpt.hpp>

namespace paravan
{

class ParavanDiagPublisher : public rclcpp::Node
{
public:
  ParavanDiagPublisher();

private:
  /* subscribers */
  rclcpp::Subscription<paravan_msgs::msg::SteeringRpt>::SharedPtr steering_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::GasBrakeRpt>::SharedPtr gas_brake_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::SteeringErrRpt>::SharedPtr steering_err_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::GasBrakeErrRpt>::SharedPtr gas_brake_err_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::ThrottleRpt>::SharedPtr throttle_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::ThrottleSensorRpt>::SharedPtr throttle_sensor_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::SteeringInitRpt>::SharedPtr steering_init_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::GasBrakeInitRpt>::SharedPtr gas_brake_init_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::SteeringMotorRpt>::SharedPtr steering_motor_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::GasBrakeMotorRpt>::SharedPtr gas_brake_motor_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::VehicleRpt>::SharedPtr vehicle_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::SystemRpt>::SharedPtr system_rpt_sub_;

  /* ros parameters */
  double steering_rpt_timeout_sec_;
  double gas_brake_rpt_timeout_sec_;
  double steering_err_rpt_timeout_sec_;
  double gas_brake_err_rpt_timeout_sec_;
  double throttle_rpt_timeout_sec_;
  double throttle_sensor_rpt_timeout_sec_;
  double steering_init_rpt_timeout_sec_;
  double gas_brake_init_rpt_timeout_sec_;
  double steering_motor_rpt_timeout_sec_;
  double gas_brake_motor_rpt_timeout_sec_;
  double vehicle_rpt_timeout_sec_;
  double system_rpt_timeout_sec_;

  /* variables */
  rclcpp::Time steering_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gas_brake_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time steering_err_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gas_brake_err_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time throttle_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time throttle_sensor_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time steering_init_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gas_brake_init_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time steering_motor_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gas_brake_motor_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time vehicle_rpt_last_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time system_rpt_last_received_time_{0, 0, RCL_ROS_TIME};

  paravan_msgs::msg::SteeringRpt::ConstSharedPtr steering_rpt_ptr_;
  paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr gas_brake_rpt_ptr_;
  paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr steering_err_rpt_ptr_;
  paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr gas_brake_err_rpt_ptr_;
  paravan_msgs::msg::ThrottleRpt::ConstSharedPtr throttle_rpt_ptr_;
  paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr throttle_sensor_rpt_ptr_;
  paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr steering_init_rpt_ptr_;
  paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr gas_brake_init_rpt_ptr_;
  paravan_msgs::msg::SteeringMotorRpt::ConstSharedPtr steering_motor_rpt_ptr_;
  paravan_msgs::msg::GasBrakeMotorRpt::ConstSharedPtr gas_brake_motor_rpt_ptr_;
  paravan_msgs::msg::VehicleRpt::ConstSharedPtr vehicle_rpt_ptr_;
  paravan_msgs::msg::SystemRpt::ConstSharedPtr system_rpt_ptr_;

  // Diagnostic Updater
  std::shared_ptr<diagnostic_updater::Updater> updater_ptr_;

  /* callbacks */
  void callbackSteeringRpt(const paravan_msgs::msg::SteeringRpt::ConstSharedPtr msg);
  void callbackGasBrakeRpt(const paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr msg);
  void callbackSteeringErrRpt(const paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr msg);
  void callbackGasBrakeErrRpt(const paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr msg);
  void callbackThrottleRpt(const paravan_msgs::msg::ThrottleRpt::ConstSharedPtr msg);
  void callbackThrottleSensorRpt(const paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr msg);
  void callbackSteeringInitRpt(const paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr msg);
  void callbackGasBrakeInitRpt(const paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr msg);
  void callbackSteeringMotorRpt(const paravan_msgs::msg::SteeringMotorRpt::ConstSharedPtr msg);
  void callbackGasBrakeMotorRpt(const paravan_msgs::msg::GasBrakeMotorRpt::ConstSharedPtr msg);
  void callbackVehicleRpt(const paravan_msgs::msg::VehicleRpt::ConstSharedPtr msg);
  void callbackSystemRpt(const paravan_msgs::msg::SystemRpt::ConstSharedPtr msg);

  /* functions */
  void checkTimeout(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void checkError(diagnostic_updater::DiagnosticStatusWrapper & stat);
  std::string getSteeringErrors();
  std::string getGasBrakeErrors();
  std::string getThrottleErrors();
};

}  // namespace paravan