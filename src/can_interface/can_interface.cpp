#include <can_interface/can_interface.hpp>
#include <rcl/time.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <utility>

using namespace std::placeholders;
using namespace std::chrono_literals;

static const double EPS = 1e-6;

namespace paravan
{

Paravan_reportPub :: Paravan_reportPub (): Node("paravanReport_publisher"), count_(0){
    RCLCPP_INFO(this->get_logger(), "---> False Paravan system now ON <---");
    control_mode_pub_ = this->create_publisher<autoware_auto_vehicle_msgs::msg::ControlModeReport>(
        "/vehicle/status/control_mode", rclcpp::QoS{1});
    vehicle_twist_pub_ = this->create_publisher<autoware_auto_vehicle_msgs::msg::VelocityReport>(
        "/vehicle/status/velocity_status", rclcpp::QoS{1});
    steering_status_pub_ = this->create_publisher<autoware_auto_vehicle_msgs::msg::SteeringReport>(
        "/vehicle/status/steering_status", rclcpp::QoS{1});
    gear_status_pub_ = this->create_publisher<autoware_auto_vehicle_msgs::msg::GearReport>(
        "/vehicle/status/gear_status", rclcpp::QoS{1});
    actuation_status_pub_ = this->create_publisher<tier4_vehicle_msgs::msg::ActuationStatusStamped>(
        "/vehicle/status/actuation_status", 1);
    steering_wheel_status_pub_ = this->create_publisher<tier4_vehicle_msgs::msg::SteeringWheelStatusStamped>(
        "/vehicle/status/steering_wheel_status", 1);
    door_status_pub_ = this->create_publisher<tier4_api_msgs::msg::DoorStatus>("/vehicle/status/door_status", 1);
    vehicle_engage_pub_ = this->create_publisher<autoware_auto_vehicle_msgs::msg::Engage>("/vehicle/engage", rclcpp::QoS{1});
    header.frame_id = "base_link";
    timer_ = this->create_wall_timer(100ms, std::bind(&Paravan_reportPub::timer_callback, this)); 
}

void Paravan_reportPub :: timer_callback(){
    header.stamp = this->now();
    // size_t count_;
    auto control_mode = autoware_auto_vehicle_msgs::msg::ControlModeReport();
    auto vehicle_twist = autoware_auto_vehicle_msgs::msg::VelocityReport();
    auto steering_status = autoware_auto_vehicle_msgs::msg::SteeringReport();
    auto gear_status = autoware_auto_vehicle_msgs::msg::GearReport();
    auto actuation_status = tier4_vehicle_msgs::msg::ActuationStatusStamped();
    auto steering_wheel_status = tier4_vehicle_msgs::msg::SteeringWheelStatusStamped();
    auto door_status = tier4_api_msgs::msg::DoorStatus();
    auto vehicle_engage = autoware_auto_vehicle_msgs::msg::Engage();

    // message.data = "Hello, world! " + std::to_string(count_++);
    RCLCPP_INFO(this->get_logger(), "Publishing: False paravan msgs");
    control_mode.stamp = header.stamp;
    control_mode_pub_->publish(control_mode);
    vehicle_twist.header= header;
    vehicle_twist_pub_->publish(vehicle_twist);
    steering_status.stamp = header.stamp;
    steering_status_pub_->publish(steering_status);
    gear_status.stamp = header.stamp;
    gear_status_pub_->publish(gear_status);
    actuation_status.header = header;
    actuation_status_pub_->publish(actuation_status);
    steering_wheel_status.stamp = header.stamp;
    steering_wheel_status_pub_->publish(steering_wheel_status);
    door_status_pub_->publish(door_status);
    vehicle_engage.stamp = header.stamp;
    vehicle_engage_pub_->publish(vehicle_engage);
}


ParavanInterface::ParavanInterface()
: Node("paravan_interface"),
  vehicle_info_(vehicle_info_util::VehicleInfoUtil(*this).getVehicleInfo())
{
  /* setup parameters */
  base_frame_id_ = declare_parameter("base_frame_id", "base_link");

  /* parameters for vehicle specifications */
  wheel_base_ = vehicle_info_.wheel_base_m;

  /* parameters for emergency stop */
  emergency_brake_ = declare_parameter("emergency_brake", 0.8);

  /* vehicle parameters */
  steering_to_wheel_angle_ratio_ =
    declare_parameter("paravan_steering_to_wheel_angle_ratio", -1.5);
  wheel_angle_to_tire_angle_ratio_ = declare_parameter("wheel_angle_to_tire_angle_ratio", 0.5);

  /* parameters for limitter */
  max_throttle_ = declare_parameter("max_throttle", 0.5);
  max_brake_ = declare_parameter("max_brake", 0.8);

  /* timeout parameters */
  power_timeout_sec_ = declare_parameter("paravan_power_timeout_sec", 0.200);
  command_timeout_sec_ = declare_parameter("command_timeout_sec", 1.0);

  /* special modes */
  simulation_ = declare_parameter("simulation", false);
  feedback_only_ = declare_parameter("feedback_only", false);

  /* subscribers */

  // From autoware
  control_cmd_sub_ = create_subscription<autoware_auto_control_msgs::msg::AckermannControlCommand>(
    "/control/command/control_cmd", 1, std::bind(&ParavanInterface::callbackControlCmd, this, _1));
  gear_cmd_sub_ = create_subscription<autoware_auto_vehicle_msgs::msg::GearCommand>(
    "/control/command/gear_cmd", 1, std::bind(&ParavanInterface::callbackGearCmd, this, _1));
  turn_indicators_cmd_sub_ =
    create_subscription<autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand>(
      "/control/command/turn_indicators_cmd", rclcpp::QoS{1},
      std::bind(&ParavanInterface::callbackTurnIndicatorsCommand, this, _1));
  hazard_lights_cmd_sub_ =
    create_subscription<autoware_auto_vehicle_msgs::msg::HazardLightsCommand>(
      "/control/command/hazard_lights_cmd", rclcpp::QoS{1},
      std::bind(&ParavanInterface::callbackHazardLightsCommand, this, _1));
  engage_cmd_sub_ = create_subscription<autoware_auto_vehicle_msgs::msg::Engage>(
    "/vehicle/engage", rclcpp::QoS{1}, std::bind(&ParavanInterface::callbackEngage, this, _1));
  actuation_cmd_sub_ = create_subscription<tier4_vehicle_msgs::msg::ActuationCommandStamped>(
    "/control/command/actuation_cmd", 1,
    std::bind(&ParavanInterface::callbackActuationCmd, this, _1));
  emergency_sub_ = create_subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>(
    "/control/command/emergency_cmd", 1,
    std::bind(&ParavanInterface::callbackEmergencyCmd, this, _1));

  // From paravan
  vehicle_rpt_sub_ = this->create_subscription<paravan_msgs::msg::VehicleRpt>(
    "vehicle_rpt", 10, std::bind(&ParavanInterface::callbackVehicleRpt, this, _1));
  system_rpt_sub_ = this->create_subscription<paravan_msgs::msg::SystemRpt>(
    "system_rpt", 10, std::bind(&ParavanInterface::callbackSystemRpt, this, _1));
  gear_rpt_sub_ = this->create_subscription<paravan_msgs::msg::GearRpt>(
    "gear_rpt", 10, std::bind(&ParavanInterface::callbackGearRpt, this, _1));

  steering_rpt_sub_ = std::make_unique<message_filters::Subscriber<paravan_msgs::msg::SteeringRpt>>(
    this, "steering_rpt");
  gas_brake_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::GasBrakeRpt>>(
      this, "gas_brake_rpt");
  steering_err_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::SteeringErrRpt>>(
      this, "steering_err_rpt");
  gas_brake_err_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::GasBrakeErrRpt>>(
      this, "gas_brake_err_rpt");
  throttle_rpt_sub_ = std::make_unique<message_filters::Subscriber<paravan_msgs::msg::ThrottleRpt>>(
    this, "throttle_rpt");
  throttle_sensor_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::ThrottleSensorRpt>>(
      this, "throttle_sensor_rpt");
  steering_init_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::SteeringInitRpt>>(
      this, "steering_init_rpt");
  gas_brake_init_rpt_sub_ =
    std::make_unique<message_filters::Subscriber<paravan_msgs::msg::GasBrakeInitRpt>>(
      this, "gas_brake_init_rpt");
  paravan_rpt_sync_ = std::make_unique<message_filters::Synchronizer<ParavanRptSyncPolicy>>(
    ParavanRptSyncPolicy(10), *steering_rpt_sub_, *gas_brake_rpt_sub_, *steering_err_rpt_sub_,
    *gas_brake_err_rpt_sub_, *throttle_rpt_sub_, *throttle_sensor_rpt_sub_, *steering_init_rpt_sub_,
    *gas_brake_init_rpt_sub_);
  paravan_rpt_sync_->registerCallback(
    std::bind(&ParavanInterface::callbackParavanRpt, this, _1, _2, _3, _4, _5, _6, _7, _8));

  /* publisher */
  // To paravan
  gas_brake_cmd_pub_ = this->create_publisher<paravan_msgs::msg::GasBrakeCmd>("gas_brake_cmd", 10);
  steering_cmd_pub_ = this->create_publisher<paravan_msgs::msg::SteeringCmd>("steering_cmd", 10);
  gear_cmd_pub_ = this->create_publisher<paravan_msgs::msg::GearCmd>("gear_cmd", 10);
  shutdown_cmd_pub_ = this->create_publisher<paravan_msgs::msg::ShutdownCmd>("shutdown_cmd", 10);
  system_cmd_pub_ = this->create_publisher<paravan_msgs::msg::SystemCmd>("system_cmd", 10);

  // To Autoware
  control_mode_pub_ = create_publisher<autoware_auto_vehicle_msgs::msg::ControlModeReport>(
    "/vehicle/status/control_mode", rclcpp::QoS{1});
  vehicle_twist_pub_ = create_publisher<autoware_auto_vehicle_msgs::msg::VelocityReport>(
    "/vehicle/status/velocity_status", rclcpp::QoS{1});
  steering_status_pub_ = create_publisher<autoware_auto_vehicle_msgs::msg::SteeringReport>(
    "/vehicle/status/steering_status", rclcpp::QoS{1});
  gear_status_pub_ = create_publisher<autoware_auto_vehicle_msgs::msg::GearReport>(
    "/vehicle/status/gear_status", rclcpp::QoS{1});
  actuation_status_pub_ = create_publisher<tier4_vehicle_msgs::msg::ActuationStatusStamped>(
    "/vehicle/status/actuation_status", 1);
  steering_wheel_status_pub_ =
    create_publisher<tier4_vehicle_msgs::msg::SteeringWheelStatusStamped>(
      "/vehicle/status/steering_wheel_status", 1);
  door_status_pub_ =
    create_publisher<tier4_api_msgs::msg::DoorStatus>("/vehicle/status/door_status", 1);
  vehicle_engage_pub_ = create_publisher<autoware_auto_vehicle_msgs::msg::Engage>(
    "/vehicle/engage", rclcpp::QoS{1});

  // Timers
  if (feedback_only_) {
    RCLCPP_WARN(this->get_logger(), "--- FEEDBACK ONLY MODE. NO COMMAND WILL BE PUBLISHED ---");
  } else {
    vehicle_cmds_timer_ = rclcpp::create_timer(
      this, get_clock(), 20ms, std::bind(&ParavanInterface::publishVehicleCmds, this));
    shutdown_cmd_timer_ = rclcpp::create_timer(
      this, get_clock(), 40ms, std::bind(&ParavanInterface::publishShutdownCmd, this));
    power_timer_ = rclcpp::create_timer(
      this, get_clock(), 100ms, std::bind(&ParavanInterface::updatePowerState, this));
  }
}

void ParavanInterface::callbackActuationCmd(
  const tier4_vehicle_msgs::msg::ActuationCommandStamped::ConstSharedPtr msg)
{
  actuation_cmd_received_time_ = this->now();
  actuation_cmd_ptr_ = msg;

  if (actuation_cmd_ptr_->actuation.accel_cmd < 0.0) {
    RCLCPP_ERROR(get_logger(), "Invalid actuation accel cmd received: %f", actuation_cmd_ptr_->actuation.accel_cmd);
  }
  if (actuation_cmd_ptr_->actuation.brake_cmd < 0.0) {
    RCLCPP_ERROR(get_logger(), "Invalid actuation brake cmd received: %f", actuation_cmd_ptr_->actuation.brake_cmd);
  }
}

void ParavanInterface::callbackEmergencyCmd(
  const tier4_vehicle_msgs::msg::VehicleEmergencyStamped::ConstSharedPtr msg)
{
  autoware_emergency_ = msg->emergency;
}

void ParavanInterface::callbackControlCmd(
  const autoware_auto_control_msgs::msg::AckermannControlCommand::ConstSharedPtr msg)
{
  control_cmd_received_time_ = this->now();
  control_cmd_ptr_ = msg;
}

void ParavanInterface::callbackGearCmd(
  const autoware_auto_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg)
{
  gear_cmd_ptr_ = msg;
}

void ParavanInterface::callbackTurnIndicatorsCommand(
  const autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand::ConstSharedPtr msg)
{
  turn_indicators_cmd_ptr_ = msg;
}

void ParavanInterface::callbackHazardLightsCommand(
  const autoware_auto_vehicle_msgs::msg::HazardLightsCommand::ConstSharedPtr msg)
{
  hazard_lights_cmd_ptr_ = msg;
}

void ParavanInterface::callbackEngage(
  const autoware_auto_vehicle_msgs::msg::Engage::ConstSharedPtr msg)
{
  if (autoware_vehicle_engage_ != msg->engage) {
    // flush old autoware commands
    actuation_cmd_ptr_ = nullptr;
    control_cmd_ptr_ = nullptr;
    gear_cmd_ptr_ = nullptr;
  }
  autoware_vehicle_engage_ = msg->engage;
}

void ParavanInterface::callbackVehicleRpt(const paravan_msgs::msg::VehicleRpt::ConstSharedPtr msg)
{
  paravan_.vehicle_rpt_ptr = msg;
}

void ParavanInterface::callbackSystemRpt(const paravan_msgs::msg::SystemRpt::ConstSharedPtr msg)
{
  paravan_.system_rpt_ptr = msg;
}

void ParavanInterface::callbackGearRpt(const paravan_msgs::msg::GearRpt::ConstSharedPtr msg)
{
  paravan_.gear_rpt_ptr = msg;
}

void ParavanInterface::callbackParavanRpt(
  const paravan_msgs::msg::SteeringRpt::ConstSharedPtr steering_rpt_ptr,
  const paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr gas_brake_rpt_ptr,
  const paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr steering_err_rpt_ptr,
  const paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr gas_brake_err_rpt_ptr,
  const paravan_msgs::msg::ThrottleRpt::ConstSharedPtr throttle_rpt_ptr,
  const paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr throttle_sensor_rpt_ptr,
  const paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr steering_init_rpt_ptr,
  const paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr gas_brake_init_rpt_ptr)
{
  const auto current_time = this->now();

  paravan_.last_rpt_received_time = current_time;
  paravan_.steering_rpt_ptr = steering_rpt_ptr;
  paravan_.gas_brake_rpt_ptr = gas_brake_rpt_ptr;
  paravan_.steering_err_rpt_ptr = steering_err_rpt_ptr;
  paravan_.gas_brake_err_rpt_ptr = gas_brake_err_rpt_ptr;
  paravan_.throttle_rpt_ptr = throttle_rpt_ptr;
  paravan_.throttle_sensor_rpt_ptr = throttle_sensor_rpt_ptr;
  paravan_.steering_init_rpt_ptr = steering_init_rpt_ptr;
  paravan_.gas_brake_init_rpt_ptr = gas_brake_init_rpt_ptr;

  if (!paravan_.system_rpt_ptr) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "SystemRpt message has not been received yet.");
    return;  // let's wait a little
  }

  if (!paravan_.vehicle_rpt_ptr) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "VehicleRpt message has not been received yet.");
    return;  // let's wait a little
  }

  if (!paravan_.gear_rpt_ptr) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "GearRpt message has not been received yet.");
    return;  // let's wait a little
  }

  if (!paravan_.is_power_on) {
    RCLCPP_INFO(this->get_logger(), "Paravan system now ON");
    paravan_.power_on_time = current_time;
  }
  paravan_.is_power_on = true;

  // initialization may take some time to start after power is on
  const bool is_initialized = (current_time - paravan_.power_on_time).seconds() > 2.0 &&
                              !paravan_.gas_brake_init_rpt_ptr->start_initialization &&
                              !paravan_.steering_init_rpt_ptr->start_initialization;
  if (!paravan_.is_initialized && is_initialized) {  // was not initialized
    RCLCPP_INFO(get_logger(), "Paravan system now initialized");
  }
  paravan_.is_initialized = is_initialized;

  paravan_.has_error = hasError();
  if (paravan_.has_error) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Paravan internal error detected");
  }

  paravan_.is_ignition_active = paravan_.gas_brake_init_rpt_ptr->ignition_active &&
                                paravan_.steering_init_rpt_ptr->ignition_active;

  paravan_.is_controller_active = paravan_.gas_brake_init_rpt_ptr->input_signal_valid &&
                                  paravan_.gas_brake_init_rpt_ptr->brake_controller_active &&
                                  paravan_.gas_brake_init_rpt_ptr->gas_controller_active &&
                                  paravan_.steering_init_rpt_ptr->input_signal_valid &&
                                  paravan_.steering_init_rpt_ptr->steering_controller_active;

  bool was_released = paravan_.is_release_mode_active;
  paravan_.is_release_mode_active = paravan_.gas_brake_init_rpt_ptr->gb_neutral_position &&
                                    !paravan_.gas_brake_init_rpt_ptr->input_signal_valid &&
                                    !paravan_.steering_init_rpt_ptr->magnetic_clutch &&
                                    !paravan_.steering_init_rpt_ptr->input_signal_valid;
  if (paravan_.is_release_mode_active) {
    if (!was_released) {
      // require user re-engage
      autoware_vehicle_engage_ = false;
      autoware_auto_vehicle_msgs::msg::Engage msg;
      msg.engage = false;
      vehicle_engage_pub_->publish(msg);
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "RELEASE mode detected");
  }

  paravan_.is_gb_neutral_position_active = paravan_.gas_brake_init_rpt_ptr->gb_neutral_position;
  if (paravan_.is_gb_neutral_position_active) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Gas/Brake neutral position active");
  }

  bool was_emergency = paravan_.is_emergency_brake_active; 
  paravan_.is_emergency_brake_active = paravan_.gas_brake_init_rpt_ptr->emergency_brake;
  if (paravan_.is_emergency_brake_active) {
    if (!was_emergency) {
      // require user re-engage
      autoware_vehicle_engage_ = false;
      autoware_auto_vehicle_msgs::msg::Engage msg;
      msg.engage = false;
      vehicle_engage_pub_->publish(msg);
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "EMERGENCY brake active");
  }

  paravan_.is_low_brake_active = paravan_.gas_brake_init_rpt_ptr->low_brake;
  if (paravan_.is_low_brake_active) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Low brake active");
  }

  paravan_.is_magnetic_clutch_engaged = paravan_.steering_init_rpt_ptr->magnetic_clutch;
  if (!paravan_.is_magnetic_clutch_engaged) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Magnetic clutch is not engaged");
  }

  if (paravan_.is_emergency_brake_active) {
    paravan_.is_reset_required = true;
  }

  // Note: reported speed is always >0 (even in reverse gear)
  const double speed_sign = paravan_.gear_rpt_ptr->gear == paravan_msgs::msg::GearRpt::REVERSE? -1 : 1;
  double current_velocity = speed_sign * paravan_.vehicle_rpt_ptr->speed;

  const double current_steering_wheel =
    paravan_.steering_rpt_ptr->steering * steering_to_wheel_angle_ratio_;
  const double current_tire_angle = current_steering_wheel * wheel_angle_to_tire_angle_ratio_;

  std_msgs::msg::Header header;
  header.frame_id = base_frame_id_;
  header.stamp = this->now();

  /* publish steering wheel status */
  {
    tier4_vehicle_msgs::msg::SteeringWheelStatusStamped steering_wheel_status_msg;
    steering_wheel_status_msg.stamp = header.stamp;
    steering_wheel_status_msg.data = static_cast<float>(current_steering_wheel);
    steering_wheel_status_pub_->publish(steering_wheel_status_msg);
  }

  /* publish vehicle control mode status */
  {
    autoware_auto_vehicle_msgs::msg::ControlModeReport control_mode_msg;
    control_mode_msg.stamp = header.stamp;
    if (paravan_.is_controller_active && !paravan_.is_release_mode_active) {
      control_mode_msg.mode = autoware_auto_vehicle_msgs::msg::ControlModeReport::AUTONOMOUS;
    } else {
      control_mode_msg.mode = autoware_auto_vehicle_msgs::msg::ControlModeReport::MANUAL;
    }
    control_mode_pub_->publish(control_mode_msg);
  }

  /* publish vehicle twist status */
  {
    autoware_auto_vehicle_msgs::msg::VelocityReport twist;
    twist.header = header;
    twist.longitudinal_velocity = current_velocity; // [m/s]
    twist.heading_rate = current_velocity * std::tan(current_tire_angle) / wheel_base_;  // [rad/s]
    vehicle_twist_pub_->publish(twist);
  }

  /* publish current shift */
  {
    autoware_auto_vehicle_msgs::msg::GearReport gear_report_msg;
    gear_report_msg.stamp = header.stamp;
    gear_report_msg.report = toAutowareShiftReportValue(*paravan_.gear_rpt_ptr);
    gear_status_pub_->publish(gear_report_msg);
  }

  /* publish steering status */
  {
    autoware_auto_vehicle_msgs::msg::SteeringReport steer_msg;
    steer_msg.stamp = header.stamp;
    steer_msg.steering_tire_angle = current_tire_angle;
    steering_status_pub_->publish(steer_msg);
  }

  /* publish actuation status */
  // Note: this is only used for calibration
  {
    tier4_vehicle_msgs::msg::ActuationStatusStamped actuation_status;
    actuation_status.header = header;
    actuation_status.status.accel_status = throttle_rpt_ptr->throttle;
    actuation_status.status.brake_status = gas_brake_rpt_ptr->brake;
    actuation_status.status.steer_status = steering_rpt_ptr->steering;
    actuation_status_pub_->publish(actuation_status);
  }
}

void ParavanInterface::updatePowerState()
{
  // paravan system is considered OFF if no message has been received for a while
  const bool prev_is_power_on = paravan_.is_power_on;
  paravan_.is_power_on =
    (this->now() - paravan_.last_rpt_received_time).seconds() <= power_timeout_sec_;

  // system was ON, and is now OFF
  if (prev_is_power_on && !paravan_.is_power_on) {
    paravan_ = ParavanState();  // reset internal state
    autoware_vehicle_engage_ = false;
    autoware_emergency_ = false;
    actuation_cmd_ptr_ = nullptr;
    control_cmd_ptr_ = nullptr;
    turn_indicators_cmd_ptr_ = nullptr;
    hazard_lights_cmd_ptr_ = nullptr;
    gear_cmd_ptr_ = nullptr;
    control_cmd_received_time_ = rclcpp::Time{0, 0, RCL_ROS_TIME};
    actuation_cmd_received_time_ = rclcpp::Time{0, 0, RCL_ROS_TIME};
    autoware_auto_vehicle_msgs::msg::Engage msg;
    msg.engage = false;
    vehicle_engage_pub_->publish(msg);
  }
}

void ParavanInterface::publishVehicleCmds()
{
  const auto current_time = this->now();

  if (simulation_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "--- SIMULATION MODE ---");
  }

  if (!paravan_.is_power_on) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Paravan system is down. Not publishing vehicle cmds.");
    return;
  }

  if (!paravan_.is_initialized) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Paravan system is not initialized. Not publishing vehicle cmds.");
    return;
  }

  if (paravan_.is_emergency_brake_active) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Paravan emergency brake active. Not publishing vehicle cmds.");
    return;
  }

  bool autoware_cmd_ready = actuation_cmd_ptr_ && control_cmd_ptr_ && gear_cmd_ptr_;

  /* check emergency and timeout from autoware */
  bool timeout = !simulation_ && autoware_cmd_ready &&
                ((current_time - control_cmd_received_time_).seconds() > command_timeout_sec_ ||
                (current_time - actuation_cmd_received_time_).seconds() > command_timeout_sec_);
  if (timeout) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Autoware vehicle command timeout");
  }

  // autoware-side issue -> emergency
  bool emergency_stop = autoware_emergency_ || timeout;

  // default target gas/brake/steering/gear
  double target_throttle_brake = 0.0;
  double target_steering = paravan_.steering_rpt_ptr->steering;
  uint8_t target_gear = paravan_.gear_rpt_ptr->gear;

  /* vehicle command */
  if (emergency_stop) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Emergency stopping");
    target_throttle_brake = -emergency_brake_;
  } else if (autoware_cmd_ready && autoware_vehicle_engage_ && !paravan_.is_release_mode_active) {
    // Note paravan cannot brake and throttle at the same time
    if (std::abs(actuation_cmd_ptr_->actuation.brake_cmd) <= EPS) {
      target_throttle_brake = std::min(std::max(0.0, actuation_cmd_ptr_->actuation.accel_cmd), max_throttle_);
    } else {
      target_throttle_brake = -std::min(std::max(0.0, actuation_cmd_ptr_->actuation.brake_cmd), max_brake_);
    }
    target_steering = control_cmd_ptr_->lateral.steering_tire_angle / wheel_angle_to_tire_angle_ratio_ / steering_to_wheel_angle_ratio_;
    target_gear = toParavanGearRptValue(*gear_cmd_ptr_);
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Overriding autoware vehicle commands");
  }

  /* publish gas/brake command */
  paravan_msgs::msg::GasBrakeCmd gas_brake_cmd;
  gas_brake_cmd.header.frame_id = base_frame_id_;
  gas_brake_cmd.header.stamp = this->now();
  gas_brake_cmd.throttle_brake = target_throttle_brake;
  gas_brake_cmd_pub_->publish(gas_brake_cmd);

  /* publish steering command */
  paravan_msgs::msg::SteeringCmd steering_cmd;
  steering_cmd.header.frame_id = base_frame_id_;
  steering_cmd.header.stamp = this->now();
  steering_cmd.steering = target_steering;
  steering_cmd_pub_->publish(steering_cmd);

  /* publish gear change command */
  paravan_msgs::msg::GearCmd gear_cmd;
  gear_cmd.header.frame_id = base_frame_id_;
  gear_cmd.header.stamp = this->now();
  gear_cmd.from_gear = paravan_.gear_rpt_ptr->gear;
  gear_cmd.to_gear = target_gear;
  gear_cmd_pub_->publish(gear_cmd);

  /* publish gateway command if necessary */
  if (paravan_.is_magnetic_clutch_engaged != autoware_vehicle_engage_) {
    paravan_msgs::msg::SystemCmd system_cmd;
    system_cmd.header.frame_id = base_frame_id_;
    system_cmd.header.stamp = this->now();
    system_cmd.gb_neutral_position = false;
    system_cmd.emergency_brake = false;
    system_cmd.low_brake = false;
    system_cmd.magnetic_clutch = autoware_vehicle_engage_;
    system_cmd_pub_->publish(system_cmd);
  }
}

void ParavanInterface::publishShutdownCmd()
{
  // shutdown is required after release or paravan emergency brake is triggered
  // send shutdown sequence automatically when ignition switch is OFF
  // at least 6 messages are required (240ms) for paravan system to reset
  if (paravan_.is_reset_required && !paravan_.is_ignition_active) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "PARAVAN reset required. Sending SHUTDOWN sequence...");
    paravan_msgs::msg::ShutdownCmd shutdown_cmd;
    shutdown_cmd.header.frame_id = base_frame_id_;
    shutdown_cmd.header.stamp = this->now();
    shutdown_cmd.shutdown = true;
    shutdown_cmd_pub_->publish(shutdown_cmd);
  } else {
    paravan_msgs::msg::ShutdownCmd shutdown_cmd;
    shutdown_cmd.header.frame_id = base_frame_id_;
    shutdown_cmd.header.stamp = this->now();
    shutdown_cmd.shutdown = false;
    shutdown_cmd_pub_->publish(shutdown_cmd);
  }
}

bool ParavanInterface::hasError()
{
  return hasSteeringError() || hasGasBrakeError() || hasThrottleError();
}

bool ParavanInterface::hasSteeringError()
{
  if (!paravan_.steering_err_rpt_ptr) {
    RCLCPP_ERROR(this->get_logger(), "No SteeringErrRpt msg has been received yet");
    return true;  // better assume error
  }
  return paravan_.steering_err_rpt_ptr->error_servo_motor_position_sensor_1 ||
         paravan_.steering_err_rpt_ptr->error_servo_motor_position_sensor_2 ||
         paravan_.steering_err_rpt_ptr->voltage_main_battery_to_high ||
         paravan_.steering_err_rpt_ptr->voltage_main_battery_to_low ||
         paravan_.steering_err_rpt_ptr->voltage_backup_battery_to_high ||
         paravan_.steering_err_rpt_ptr->voltage_backup_battery_to_low ||
         paravan_.steering_err_rpt_ptr->controller_temperature_to_critical_high ||
         paravan_.steering_err_rpt_ptr->controller_temperature_to_critical_low ||
         paravan_.steering_err_rpt_ptr->inconsistent_software_version ||
         paravan_.steering_err_rpt_ptr->internal_can_communication_error ||
         paravan_.steering_err_rpt_ptr->flash_crc_failure ||
         paravan_.steering_err_rpt_ptr->ram_check_failure ||
         paravan_.steering_err_rpt_ptr->error_servo_motor_1_str_power_drain ||
         paravan_.steering_err_rpt_ptr->error_servo_motor_2_str_power_drain ||
         paravan_.steering_err_rpt_ptr->error_servo_motor_position_sensor_3 ||
         paravan_.steering_err_rpt_ptr->h_bridge_1_failure ||
         paravan_.steering_err_rpt_ptr->h_bridge_2_failure ||
         paravan_.steering_err_rpt_ptr->h_bridge_3_failure ||
         paravan_.steering_err_rpt_ptr->error_5_v_power_supply_1 ||
         paravan_.steering_err_rpt_ptr->error_5_v_power_supply_2 ||
         paravan_.steering_err_rpt_ptr->error_5_v_power_supply_3 ||
         paravan_.steering_err_rpt_ptr->error_3_3_v_power_supply_1 ||
         paravan_.steering_err_rpt_ptr->error_3_3_v_power_supply_2 ||
         paravan_.steering_err_rpt_ptr->error_negative_voltage_power_supply_1 ||
         paravan_.steering_err_rpt_ptr->error_negative_voltage_power_supply_2 ||
         paravan_.steering_err_rpt_ptr->error_negative_voltage_power_supply_3 ||
         paravan_.steering_err_rpt_ptr->verification_error_1 ||
         paravan_.steering_err_rpt_ptr->verification_error_2 ||
         paravan_.steering_err_rpt_ptr->reset_while_operating ||
         paravan_.steering_err_rpt_ptr->position_sensor_servo_motors_implausible ||
         paravan_.steering_err_rpt_ptr->controller_temperature_to_high ||
         paravan_.steering_err_rpt_ptr->error_memory_80_full ||
         paravan_.steering_err_rpt_ptr->error_memory_100_full ||
         paravan_.steering_err_rpt_ptr->boot_error ||
         paravan_.steering_err_rpt_ptr->runtime_error ||
         paravan_.steering_err_rpt_ptr->overload_motor_power ||
         paravan_.steering_err_rpt_ptr->low_buffer_battery_rtc ||
         paravan_.steering_err_rpt_ptr->wrong_password_entered ||
         paravan_.steering_err_rpt_ptr->critical_error_detected ||
         paravan_.steering_err_rpt_ptr->diagnostic_active;
}

bool ParavanInterface::hasGasBrakeError()
{
  if (!paravan_.gas_brake_err_rpt_ptr) {
    RCLCPP_ERROR(this->get_logger(), "No GasBrakeErrRpt msg has been received yet");
    return true;  // better assume error
  }
  return paravan_.gas_brake_err_rpt_ptr->error_servo_motor_position_sensor_1 ||
         paravan_.gas_brake_err_rpt_ptr->error_servo_motor_position_sensor_2 ||
         paravan_.gas_brake_err_rpt_ptr->voltage_main_battery_to_high ||
         paravan_.gas_brake_err_rpt_ptr->voltage_main_battery_to_low ||
         paravan_.gas_brake_err_rpt_ptr->voltage_backup_battery_to_high ||
         paravan_.gas_brake_err_rpt_ptr->voltage_backup_battery_to_low ||
         paravan_.gas_brake_err_rpt_ptr->error_servo_motor_1_gb_power_drain ||
         paravan_.gas_brake_err_rpt_ptr->error_servo_motor_2_gb_power_drain ||
         paravan_.gas_brake_err_rpt_ptr->controller_temperature_to_critical_high ||
         paravan_.gas_brake_err_rpt_ptr->controller_temperature_to_critical_low ||
         paravan_.gas_brake_err_rpt_ptr->inconsistent_software_version ||
         paravan_.gas_brake_err_rpt_ptr->internal_can_communication_error ||
         paravan_.gas_brake_err_rpt_ptr->flash_crc_failure ||
         paravan_.gas_brake_err_rpt_ptr->ram_check_failure ||
         paravan_.gas_brake_err_rpt_ptr->error_servo_motor_position_sensor_3 ||
         paravan_.gas_brake_err_rpt_ptr->h_bridge_1_failure ||
         paravan_.gas_brake_err_rpt_ptr->h_bridge_2_failure ||
         paravan_.gas_brake_err_rpt_ptr->h_bridge_3_failure ||
         paravan_.gas_brake_err_rpt_ptr->error_5_v_power_supply_1 ||
         paravan_.gas_brake_err_rpt_ptr->error_5_v_power_supply_2 ||
         paravan_.gas_brake_err_rpt_ptr->error_5_v_power_supply_3 ||
         paravan_.gas_brake_err_rpt_ptr->error_3_3_v_power_supply_1 ||
         paravan_.gas_brake_err_rpt_ptr->error_3_3_v_power_supply_2 ||
         paravan_.gas_brake_err_rpt_ptr->error_negative_voltage_power_supply_1 ||
         paravan_.gas_brake_err_rpt_ptr->error_negative_voltage_power_supply_2 ||
         paravan_.gas_brake_err_rpt_ptr->error_negative_voltage_power_supply_3 ||
         paravan_.gas_brake_err_rpt_ptr->verification_error_1 ||
         paravan_.gas_brake_err_rpt_ptr->verification_error_2 ||
         paravan_.gas_brake_err_rpt_ptr->reset_while_operating ||
         paravan_.gas_brake_err_rpt_ptr->position_sensor_servo_motors_implausible ||
         paravan_.gas_brake_err_rpt_ptr->controller_temperature_to_high ||
         paravan_.gas_brake_err_rpt_ptr->error_memory_80_full ||
         paravan_.gas_brake_err_rpt_ptr->error_memory_100_full ||
         paravan_.gas_brake_err_rpt_ptr->boot_error ||
         paravan_.gas_brake_err_rpt_ptr->runtime_error ||
         paravan_.gas_brake_err_rpt_ptr->overload_motor_power ||
         paravan_.gas_brake_err_rpt_ptr->low_buffer_battery_rtc ||
         paravan_.gas_brake_err_rpt_ptr->wrong_password_entered ||
         paravan_.gas_brake_err_rpt_ptr->critical_error_detected ||
         paravan_.gas_brake_err_rpt_ptr->diagnostic_active;
}

bool ParavanInterface::hasThrottleError()
{
  if (!paravan_.throttle_rpt_ptr) {
    RCLCPP_ERROR(this->get_logger(), "No ThrottleRptPtr msg has been received yet");
    return true;  // better assume error
  }
  return paravan_.throttle_rpt_ptr->input_1_voltage_out_of_range ||
         paravan_.throttle_rpt_ptr->input_2_voltage_out_of_range ||
         paravan_.throttle_rpt_ptr->output_1_voltage_not_reached ||
         paravan_.throttle_rpt_ptr->output_2_voltage_not_reached ||
         paravan_.throttle_rpt_ptr->can_values_from_sd_comparator_1_2 ||
         paravan_.throttle_rpt_ptr->can_values_from_sd_comparator_2_3 ||
         paravan_.throttle_rpt_ptr->can_values_from_sd_comparator_1_3 ||
         paravan_.throttle_rpt_ptr->eeprom_calibration_values_not_valid ||
         paravan_.throttle_rpt_ptr->can_timeout;
}

int32_t ParavanInterface::toAutowareShiftReportValue(const paravan_msgs::msg::GearRpt& gear)
{  
  switch(gear.gear)
  {
    case paravan_msgs::msg::GearRpt::UNKNOWN:
      return autoware_auto_vehicle_msgs::msg::GearReport::NONE;
    case paravan_msgs::msg::GearRpt::PARKING:
      return autoware_auto_vehicle_msgs::msg::GearReport::PARK;
    case paravan_msgs::msg::GearRpt::REVERSE:
      return autoware_auto_vehicle_msgs::msg::GearReport::REVERSE;
    case paravan_msgs::msg::GearRpt::NEUTRAL:
      return autoware_auto_vehicle_msgs::msg::GearReport::NEUTRAL;
    case paravan_msgs::msg::GearRpt::DRIVE:
      return autoware_auto_vehicle_msgs::msg::GearReport::DRIVE;
    default:
      return autoware_auto_vehicle_msgs::msg::GearReport::NONE;
  }
}

uint8_t ParavanInterface::toParavanGearRptValue(const autoware_auto_vehicle_msgs::msg::GearCommand& gear)
{
  switch(gear.command)
  {
    case autoware_auto_vehicle_msgs::msg::GearCommand::NONE:
      return paravan_msgs::msg::GearRpt::UNKNOWN;
    case autoware_auto_vehicle_msgs::msg::GearCommand::PARK:
      return paravan_msgs::msg::GearRpt::PARKING;
    case autoware_auto_vehicle_msgs::msg::GearCommand::REVERSE:
      return paravan_msgs::msg::GearRpt::REVERSE;
    case autoware_auto_vehicle_msgs::msg::GearCommand::NEUTRAL:
      return paravan_msgs::msg::GearRpt::NEUTRAL;
    case autoware_auto_vehicle_msgs::msg::GearCommand::DRIVE:
      return paravan_msgs::msg::GearRpt::DRIVE;
    default:
      return autoware_auto_vehicle_msgs::msg::GearCommand::NONE;
  }
}


}  // namespace paravan