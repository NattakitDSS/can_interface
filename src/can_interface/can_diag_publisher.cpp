#include <diagnostic_updater/publisher.hpp>
#include <diagnostic_updater/update_functions.hpp>
#include <can_interface/can_diag_publisher.hpp>
#include <numeric>
#include <sstream>

namespace paravan {
  
ParavanDiagPublisher::ParavanDiagPublisher()
  : Node("paravan_diag_publisher")
{
  using std::placeholders::_1;

  /* ros parameters */
  const double update_rate = declare_parameter("update_rate", 1.0);

  steering_rpt_timeout_sec_ = declare_parameter("steering_rpt_timeout_sec", 0.050);
  gas_brake_rpt_timeout_sec_ = declare_parameter("gas_brake_rpt_timeout_sec", 0.050);
  steering_err_rpt_timeout_sec_ = declare_parameter("steering_err_rpt_timeout_sec", 0.050);
  gas_brake_err_rpt_timeout_sec_ = declare_parameter("gas_brake_err_rpt_timeout_sec", 0.050);
  throttle_rpt_timeout_sec_ = declare_parameter("throttle_rpt_timeout_sec", 0.050);
  throttle_sensor_rpt_timeout_sec_ = declare_parameter("throttle_sensor_rpt_timeout_sec", 0.050);
  steering_init_rpt_timeout_sec_ = declare_parameter("steering_init_rpt_timeout_sec", 0.050);
  gas_brake_init_rpt_timeout_sec_ = declare_parameter("gas_brake_init_rpt_timeout_sec", 0.050);
  steering_motor_rpt_timeout_sec_ = declare_parameter("steering_motor_rpt_timeout_sec", 0.200);
  gas_brake_motor_rpt_timeout_sec_ = declare_parameter("gas_brake_motor_rpt_timeout_sec", 0.200);
  vehicle_rpt_timeout_sec_ = declare_parameter("vehicle_rpt_timeout_sec", 0.200);
  system_rpt_timeout_sec_ = declare_parameter("system_rpt_timeout_sec", 0.200);

  /* register subscribers */
  steering_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SteeringRpt>(
    "steering_rpt", 10, std::bind(&ParavanDiagPublisher::callbackSteeringRpt, this, _1));
  gas_brake_rpt_sub_ = this->create_subscription<paravan_msgs::msg::GasBrakeRpt>(
    "gas_brake_rpt", 10, std::bind(&ParavanDiagPublisher::callbackGasBrakeRpt, this, _1));
  steering_err_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SteeringErrRpt>(
    "steering_err_rpt", 10, std::bind(&ParavanDiagPublisher::callbackSteeringErrRpt, this, _1));
  gas_brake_err_rpt_sub_ = this->create_subscription<paravan_msgs::msg::GasBrakeErrRpt>(
    "gas_brake_err_rpt", 10, std::bind(&ParavanDiagPublisher::callbackGasBrakeErrRpt, this, _1));
  throttle_rpt_sub_ = this->create_subscription<paravan_msgs::msg::ThrottleRpt>(
    "throttle_rpt", 10, std::bind(&ParavanDiagPublisher::callbackThrottleRpt, this, _1));
  throttle_sensor_rpt_sub_ = this->create_subscription<paravan_msgs::msg::ThrottleSensorRpt>(
    "throttle_sensor_rpt", 10, std::bind(&ParavanDiagPublisher::callbackThrottleSensorRpt, this, _1));
  steering_init_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SteeringInitRpt>(
    "steering_init_rpt", 10, std::bind(&ParavanDiagPublisher::callbackSteeringInitRpt, this, _1));
  gas_brake_init_rpt_sub_ = this->create_subscription<paravan_msgs::msg::GasBrakeInitRpt>(
    "gas_brake_init_rpt", 10, std::bind(&ParavanDiagPublisher::callbackGasBrakeInitRpt, this, _1));
  steering_motor_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SteeringMotorRpt>(
    "steering_motor_rpt", 10, std::bind(&ParavanDiagPublisher::callbackSteeringMotorRpt, this, _1));
  gas_brake_motor_rpt_sub_ = this->create_subscription<paravan_msgs::msg::GasBrakeMotorRpt>(
    "gas_brake_motor_rpt", 10, std::bind(&ParavanDiagPublisher::callbackGasBrakeMotorRpt, this, _1));
  vehicle_rpt_sub_ = this->create_subscription<paravan_msgs::msg::VehicleRpt>(
    "vehicle_rpt", 10, std::bind(&ParavanDiagPublisher::callbackVehicleRpt, this, _1));
  system_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SystemRpt>(
    "system_rpt", 10, std::bind(&ParavanDiagPublisher::callbackSystemRpt, this, _1));

  /* Diagnostic Updater */
  updater_ptr_ = std::make_shared<diagnostic_updater::Updater>(this, 1.0 / update_rate);
  updater_ptr_->setHardwareID("paravan_checker");
  updater_ptr_->add("timeout checker", this, &ParavanDiagPublisher::checkTimeout);
  updater_ptr_->add("error checker", this, &ParavanDiagPublisher::checkError);
}

void ParavanDiagPublisher::callbackSteeringRpt(const paravan_msgs::msg::SteeringRpt::ConstSharedPtr msg)
{
  steering_rpt_last_received_time_ = this->now();
  steering_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackGasBrakeRpt(const paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr msg)
{
  gas_brake_rpt_last_received_time_ = this->now();
  gas_brake_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackSteeringErrRpt(
  const paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr msg)
{
  steering_err_rpt_last_received_time_ = this->now();
  steering_err_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackGasBrakeErrRpt(const paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr msg)
{
  gas_brake_err_rpt_last_received_time_ = this->now();
  gas_brake_err_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackThrottleRpt(const paravan_msgs::msg::ThrottleRpt::ConstSharedPtr msg)
{
  throttle_rpt_last_received_time_ = this->now();
  throttle_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackThrottleSensorRpt(
  const paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr msg)
{
  throttle_sensor_rpt_last_received_time_ = this->now();
  throttle_sensor_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackSteeringInitRpt(
  const paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr msg)
{
  steering_init_rpt_last_received_time_ = this->now();
  steering_init_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackGasBrakeInitRpt(
  const paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr msg)
{
  gas_brake_init_rpt_last_received_time_ = this->now();
  gas_brake_init_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackSteeringMotorRpt(
  const paravan_msgs::msg::SteeringMotorRpt::ConstSharedPtr msg)
{
  steering_motor_rpt_last_received_time_ = this->now();
  steering_motor_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackGasBrakeMotorRpt(
  const paravan_msgs::msg::GasBrakeMotorRpt::ConstSharedPtr msg)
{
  gas_brake_motor_rpt_last_received_time_ = this->now();
  gas_brake_motor_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackVehicleRpt(const paravan_msgs::msg::VehicleRpt::ConstSharedPtr msg)
{
  vehicle_rpt_last_received_time_ = this->now();
  vehicle_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::callbackSystemRpt(const paravan_msgs::msg::SystemRpt::ConstSharedPtr msg)
{
  system_rpt_last_received_time_ = this->now();
  system_rpt_ptr_ = msg;
}

void ParavanDiagPublisher::checkTimeout(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  rclcpp::Time now = this->now();
  double timeout_steering_rpt = (now - steering_rpt_last_received_time_).seconds() - steering_rpt_timeout_sec_;
  if (timeout_steering_rpt > 0.0) {
    stat.addf("steering_rpt", "missing for: %f", timeout_steering_rpt);
  }
  double timeout_brake_rpt = (now - gas_brake_rpt_last_received_time_).seconds() - gas_brake_rpt_timeout_sec_;
  if (timeout_brake_rpt > 0.0) {
    stat.addf("gas_brake_rpt", "missing for: %f", timeout_brake_rpt);
  }
  double timeout_steering_err_rpt = (now - steering_err_rpt_last_received_time_).seconds() - steering_err_rpt_timeout_sec_;
  if (timeout_steering_err_rpt > 0.0) {
    stat.addf("steering_err_rpt", "missing for: %f", timeout_steering_err_rpt);
  }
  double timeout_brake_err_rpt = (now - gas_brake_err_rpt_last_received_time_).seconds() - gas_brake_err_rpt_timeout_sec_;
  if (timeout_brake_err_rpt > 0.0) {
    stat.addf("gas_brake_err_rpt", "missing for: %f", timeout_brake_err_rpt);
  }
  double timeout_throttle_rpt = (now - throttle_rpt_last_received_time_).seconds() - throttle_rpt_timeout_sec_;
  if (timeout_throttle_rpt > 0.0) {
    stat.addf("throttle_rpt", "missing for: %f", timeout_throttle_rpt);
  }
  double timeout_throttle_sensor_rpt = (now - throttle_sensor_rpt_last_received_time_).seconds() - throttle_sensor_rpt_timeout_sec_;
  if (timeout_throttle_sensor_rpt > 0.0) {
    stat.addf("throttle_sensor_rpt", "missing for: %f", timeout_throttle_sensor_rpt);
  }
  double timeout_steering_init_rpt = (now - steering_init_rpt_last_received_time_).seconds() - steering_init_rpt_timeout_sec_;
  if (timeout_steering_init_rpt > 0.0) {
    stat.addf("steering_init_rpt", "missing for: %f", timeout_steering_init_rpt);
  }
  double timeout_brake_init_rpt = (now - gas_brake_init_rpt_last_received_time_).seconds() - gas_brake_init_rpt_timeout_sec_;
  if (timeout_brake_init_rpt > 0.0) {
    stat.addf("gas_brake_init_rpt", "missing for: %f", timeout_brake_init_rpt);
  }
  double timeout_steering_motor_rpt = (now - steering_motor_rpt_last_received_time_).seconds() - steering_motor_rpt_timeout_sec_;
  if (timeout_steering_motor_rpt > 0.0) {
    stat.addf("steering_motor_rpt", "missing for: %f", timeout_steering_motor_rpt);
  }
  double timeout_brake_motor_rpt = (now - gas_brake_motor_rpt_last_received_time_).seconds() - gas_brake_motor_rpt_timeout_sec_;
  if (timeout_brake_motor_rpt > 0.0) {
    stat.addf("gas_brake_motor_rpt", "missing for: %f", timeout_brake_motor_rpt);
  }
  double timeout_vehicle_rpt = (now - vehicle_rpt_last_received_time_).seconds() - vehicle_rpt_timeout_sec_;
  if (timeout_vehicle_rpt > 0.0) {
    stat.addf("vehicle_rpt", "missing for: %f", timeout_vehicle_rpt);
  }
  double timeout_system_rpt = (now - system_rpt_last_received_time_).seconds() - system_rpt_timeout_sec_;
  if (timeout_system_rpt > 0.0) {
    stat.addf("system_rpt", "missing for: %f", timeout_system_rpt);
  }

  if (!stat.values.empty()) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Timeout");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Ok");
  }
}

void ParavanDiagPublisher::checkError(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  std::string steering_errors = getSteeringErrors();
  if (!steering_errors.empty()) {
    stat.add("Steering errors", steering_errors);
  }

  std::string gas_brake_errors = getGasBrakeErrors();
  if (!gas_brake_errors.empty()) {
    stat.add("GasBrake errors", gas_brake_errors);
  }

  std::string gas_interface_errors = getThrottleErrors();
  if (!gas_interface_errors.empty()) {
    stat.add("Throttle errors", gas_interface_errors);
  }

  if (!stat.values.empty()) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Hardware errors");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Ok");
  }
}

std::string ParavanDiagPublisher::getSteeringErrors() 
{
  if (!steering_err_rpt_ptr_) return "";

  std::ostringstream steering_errors;
  if(steering_err_rpt_ptr_->error_servo_motor_position_sensor_1)
    steering_errors << "Error servo motor position sensor 1; ";
  if(steering_err_rpt_ptr_->error_servo_motor_position_sensor_2)
    steering_errors << "Error servo motor position sensor 2; ";
  if(steering_err_rpt_ptr_->voltage_main_battery_to_high)
    steering_errors << "Voltage main battery to high; ";
  if(steering_err_rpt_ptr_->voltage_main_battery_to_low)
    steering_errors << "Voltage main battery to low; ";
  if(steering_err_rpt_ptr_->voltage_backup_battery_to_high)
    steering_errors << "Voltage backup battery to high; ";
  if(steering_err_rpt_ptr_->voltage_backup_battery_to_low)
    steering_errors << "Voltage backup battery to low; ";
  if(steering_err_rpt_ptr_->controller_temperature_to_critical_high)
    steering_errors << "Controller temperature to critical high; ";
  if(steering_err_rpt_ptr_->controller_temperature_to_critical_low)
    steering_errors << "Controller temperature to critical high; ";
  if(steering_err_rpt_ptr_->inconsistent_software_version)
    steering_errors << "Inconsistent software version; ";
  if(steering_err_rpt_ptr_->internal_can_communication_error)
    steering_errors << "Internal CAN communication error; ";
  if(steering_err_rpt_ptr_->flash_crc_failure)
    steering_errors << "Flash CRC failure; ";
  if(steering_err_rpt_ptr_->ram_check_failure)
    steering_errors << "RAM Check failure; ";
  if(steering_err_rpt_ptr_->error_servo_motor_1_str_power_drain)
    steering_errors << "Error servo motor1 STR, power drain; ";
  if(steering_err_rpt_ptr_->error_servo_motor_2_str_power_drain)
    steering_errors << "Error servo motor2 STR, power drain; ";
  if(steering_err_rpt_ptr_->error_servo_motor_position_sensor_3)
    steering_errors << "Error servor motor position sensor3; ";
  if(steering_err_rpt_ptr_->h_bridge_1_failure)
    steering_errors << "H-bridge 1 failure; ";
  if(steering_err_rpt_ptr_->h_bridge_2_failure)
    steering_errors << "H-bridge 2 failure; ";
  if(steering_err_rpt_ptr_->h_bridge_3_failure)
    steering_errors << "H-bridge 3 failure; ";
  if(steering_err_rpt_ptr_->error_5_v_power_supply_1)
    steering_errors << "Error 5V power supply 1; ";
  if(steering_err_rpt_ptr_->error_5_v_power_supply_2)
    steering_errors << "Error 5V power supply 2; ";
  if(steering_err_rpt_ptr_->error_5_v_power_supply_3)
    steering_errors << "Error 5V power supply 3; ";
  if(steering_err_rpt_ptr_->error_3_3_v_power_supply_1)
    steering_errors << "Error 3.3V power supply 1; ";
  if(steering_err_rpt_ptr_->error_3_3_v_power_supply_2)
    steering_errors << "RXError 3.3V power supply 2; ";
  if(steering_err_rpt_ptr_->error_negative_voltage_power_supply_1)
    steering_errors << "Error negative voltage powersupply 1; ";
  if(steering_err_rpt_ptr_->error_negative_voltage_power_supply_2)
    steering_errors << "Error negative voltage power supply 2; ";
  if(steering_err_rpt_ptr_->error_negative_voltage_power_supply_3)
    steering_errors << "Error negative voltage power supply 3; ";
  if(steering_err_rpt_ptr_->verification_error_1)
    steering_errors << "Verification error 1; ";
  if(steering_err_rpt_ptr_->verification_error_2)
    steering_errors << "Verification error 2; ";
  if(steering_err_rpt_ptr_->reset_while_operating)
    steering_errors << "RESET whileoperating; ";
  if(steering_err_rpt_ptr_->position_sensor_servo_motors_implausible)
    steering_errors << "Position sensor servomotors implausible; ";
  if(steering_err_rpt_ptr_->controller_temperature_to_high)
    steering_errors << "Controller temperature to high; ";
  if(steering_err_rpt_ptr_->error_memory_80_full)
    steering_errors << "Error memory 80%% full; ";
  if(steering_err_rpt_ptr_->error_memory_100_full)
    steering_errors << "Error memory 100%% full; ";
  if(steering_err_rpt_ptr_->boot_error)
    steering_errors << "Boot error; ";
  if(steering_err_rpt_ptr_->runtime_error)
    steering_errors << "Runtime error; ";
  if(steering_err_rpt_ptr_->overload_motor_power)
    steering_errors << "Overload motor power; ";
  if(steering_err_rpt_ptr_->low_buffer_battery_rtc)
    steering_errors << "Low buffer battery (RTC); ";
  if(steering_err_rpt_ptr_->wrong_password_entered)
    steering_errors << "Wrong password entered; ";
  if(steering_err_rpt_ptr_->critical_error_detected)
    steering_errors << "Critical Error detected; ";
  if(steering_err_rpt_ptr_->diagnostic_active)
    steering_errors << "Diagnostic active; ";
  return steering_errors.str();
}

std::string ParavanDiagPublisher::getGasBrakeErrors()
{
  if (!gas_brake_err_rpt_ptr_) return "";

  std::ostringstream brake_errors;
  if(gas_brake_err_rpt_ptr_->error_servo_motor_position_sensor_1)
    brake_errors << "Error servo motor position sensor 1; ";
  if(gas_brake_err_rpt_ptr_->error_servo_motor_position_sensor_2)
    brake_errors << "Error servo motor position sensor 2; ";
  if(gas_brake_err_rpt_ptr_->voltage_main_battery_to_high)
    brake_errors << "Voltage main battery to high; ";
  if(gas_brake_err_rpt_ptr_->voltage_main_battery_to_low)
    brake_errors << "Voltage main battery to low; ";
  if(gas_brake_err_rpt_ptr_->voltage_backup_battery_to_high)
    brake_errors << "Voltage backup battery to high; ";
  if(gas_brake_err_rpt_ptr_->voltage_backup_battery_to_low)
    brake_errors << "Voltage backup battery to low; ";
  if(gas_brake_err_rpt_ptr_->error_servo_motor_1_gb_power_drain)
    brake_errors << "Error servo motor1 GB, power drain; ";
  if(gas_brake_err_rpt_ptr_->error_servo_motor_2_gb_power_drain)
    brake_errors << "Error servo motor2 GB, power drain; ";
  if(gas_brake_err_rpt_ptr_->controller_temperature_to_critical_high)
    brake_errors << "Controller temperature to critical high; ";
  if(gas_brake_err_rpt_ptr_->controller_temperature_to_critical_low)
    brake_errors << "Controller temperature to critical low; ";
  if(gas_brake_err_rpt_ptr_->inconsistent_software_version)
    brake_errors << "Inconsistent software version; ";
  if(gas_brake_err_rpt_ptr_->internal_can_communication_error)
    brake_errors << "Internal CAN communication error; ";
  if(gas_brake_err_rpt_ptr_->flash_crc_failure)
    brake_errors << "Flash CRC failure; ";
  if(gas_brake_err_rpt_ptr_->ram_check_failure)
    brake_errors << "RAM Check failure; ";
  if(gas_brake_err_rpt_ptr_->error_servo_motor_position_sensor_3)
    brake_errors << "Error servo motor position sensor 3; ";
  if(gas_brake_err_rpt_ptr_->h_bridge_1_failure)
    brake_errors << "H-bridge 1 failure; ";
  if(gas_brake_err_rpt_ptr_->h_bridge_2_failure)
    brake_errors << "H-bridge 2 failure; ";
  if(gas_brake_err_rpt_ptr_->h_bridge_3_failure)
    brake_errors << "H-bridge 3 failure; ";
  if(gas_brake_err_rpt_ptr_->error_5_v_power_supply_1)
    brake_errors << "Mistaker  5V power supply 1  ; ";
  if(gas_brake_err_rpt_ptr_->error_5_v_power_supply_2)
    brake_errors << "Error 5V power supply 2  ; ";
  if(gas_brake_err_rpt_ptr_->error_5_v_power_supply_3)
    brake_errors << "Error 5V power supply 3  ; ";
  if(gas_brake_err_rpt_ptr_->error_3_3_v_power_supply_1)
    brake_errors << "Mistaker 3.3V power supply 1; ";
  if(gas_brake_err_rpt_ptr_->error_3_3_v_power_supply_2)
    brake_errors << "RXError 3.3V power supply 2; ";
  if(gas_brake_err_rpt_ptr_->error_negative_voltage_power_supply_1)
    brake_errors << "error negative voltage power supply 1; ";
  if(gas_brake_err_rpt_ptr_->error_negative_voltage_power_supply_2)
    brake_errors << "Errornegative voltage power supply 2; ";
  if(gas_brake_err_rpt_ptr_->error_negative_voltage_power_supply_3)
    brake_errors << "Error negative voltage power supply 3; ";
  if(gas_brake_err_rpt_ptr_->verification_error_1)
    brake_errors << "Verification error 1; ";
  if(gas_brake_err_rpt_ptr_->verification_error_2)
    brake_errors << "Verification error 2; ";
  if(gas_brake_err_rpt_ptr_->reset_while_operating)
    brake_errors << "RESET while operating; ";
  if(gas_brake_err_rpt_ptr_->position_sensor_servo_motors_implausible)
    brake_errors << "Position sensor servo motors implausible; ";
  if(gas_brake_err_rpt_ptr_->controller_temperature_to_high)
    brake_errors << "Versusller temperature to high; ";
  if(gas_brake_err_rpt_ptr_->error_memory_80_full)
    brake_errors << "Error memory 80%% full; ";
  if(gas_brake_err_rpt_ptr_->error_memory_100_full)
    brake_errors << "Error memory 100%% full; ";
  if(gas_brake_err_rpt_ptr_->boot_error)
    brake_errors << "Boot error; ";
  if(gas_brake_err_rpt_ptr_->runtime_error)
    brake_errors << "Runtime error; ";
  if(gas_brake_err_rpt_ptr_->overload_motor_power)
    brake_errors << "Overload motor power; ";
  if(gas_brake_err_rpt_ptr_->low_buffer_battery_rtc)
    brake_errors << "Low buffer battery (RTC); ";
  if(gas_brake_err_rpt_ptr_->wrong_password_entered)
    brake_errors << "Wrong password entered; ";
  if(gas_brake_err_rpt_ptr_->critical_error_detected)
    brake_errors << "Critical Errordetected; ";
  if(gas_brake_err_rpt_ptr_->diagnostic_active)
    brake_errors << "Diagnostic active; ";
  return brake_errors.str();
}

std::string ParavanDiagPublisher::getThrottleErrors()
{
  if (!throttle_rpt_ptr_) return "";

  std::ostringstream throttle_errors;
  if(throttle_rpt_ptr_->input_1_voltage_out_of_range)
    throttle_errors << "Input 1 voltage out of range; ";
  if(throttle_rpt_ptr_->input_2_voltage_out_of_range)
    throttle_errors << "Input 2 voltage out of range; ";
  if(throttle_rpt_ptr_->output_1_voltage_not_reached)
    throttle_errors << "Output 1 voltage not reached; ";
  if(throttle_rpt_ptr_->output_2_voltage_not_reached)
    throttle_errors << "Output 2 voltage not reached; ";
  if(throttle_rpt_ptr_->can_values_from_sd_comparator_1_2)
    throttle_errors << "CAN values from SD: Comparator 1_2; ";
  if(throttle_rpt_ptr_->can_values_from_sd_comparator_2_3)
    throttle_errors << "CAN values from SD: Comparator 2_3; ";
  if(throttle_rpt_ptr_->can_values_from_sd_comparator_1_3)
    throttle_errors << "CAN values from SD: Comparator 1_3; ";
  if(throttle_rpt_ptr_->eeprom_calibration_values_not_valid)
    throttle_errors << "EEPROM calibration values not valid; ";
  if(throttle_rpt_ptr_->can_timeout)
    throttle_errors << "CAN Timeout; ";
  return throttle_errors.str();
}

} // namespace paravan