#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <tier4_api_utils/tier4_api_utils.hpp>
#include <vehicle_info_util/vehicle_info_util.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/engage.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/hazard_lights_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>
#include <paravan_msgs/msg/gas_brake_cmd.hpp>
#include <paravan_msgs/msg/gas_brake_err_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_init_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_motor_rpt.hpp>
#include <paravan_msgs/msg/gas_brake_rpt.hpp>
#include <paravan_msgs/msg/gear_rpt.hpp>
#include <paravan_msgs/msg/gear_cmd.hpp>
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
#include <tier4_api_msgs/msg/door_status.hpp>
#include <tier4_external_api_msgs/srv/set_door.hpp>
#include <tier4_vehicle_msgs/msg/actuation_command_stamped.hpp>
#include <tier4_vehicle_msgs/msg/actuation_status_stamped.hpp>
#include <tier4_vehicle_msgs/msg/steering_wheel_status_stamped.hpp>
#include <tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>

namespace paravan
{

class ParavanInterface : public rclcpp::Node
{
public:
  ParavanInterface();

private:
  using ParavanRptSyncPolicy = message_filters::sync_policies::ApproximateTime<
    paravan_msgs::msg::SteeringRpt, paravan_msgs::msg::GasBrakeRpt,
    paravan_msgs::msg::SteeringErrRpt, paravan_msgs::msg::GasBrakeErrRpt,
    paravan_msgs::msg::ThrottleRpt, paravan_msgs::msg::ThrottleSensorRpt,
    paravan_msgs::msg::SteeringInitRpt, paravan_msgs::msg::GasBrakeInitRpt>;

  /* subscribers */
  // From Autoware
  rclcpp::Subscription<autoware_auto_control_msgs::msg::AckermannControlCommand>::SharedPtr
    control_cmd_sub_;
  rclcpp::Subscription<autoware_auto_vehicle_msgs::msg::GearCommand>::SharedPtr gear_cmd_sub_;
  rclcpp::Subscription<autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand>::SharedPtr
    turn_indicators_cmd_sub_;
  rclcpp::Subscription<autoware_auto_vehicle_msgs::msg::HazardLightsCommand>::SharedPtr
    hazard_lights_cmd_sub_;
  rclcpp::Subscription<autoware_auto_vehicle_msgs::msg::Engage>::SharedPtr engage_cmd_sub_;
  rclcpp::Subscription<tier4_vehicle_msgs::msg::ActuationCommandStamped>::SharedPtr
    actuation_cmd_sub_;
  rclcpp::Subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>::SharedPtr emergency_sub_;

  // From Paravan
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::SteeringRpt>> steering_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::GasBrakeRpt>> gas_brake_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::SteeringErrRpt>>
    steering_err_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::GasBrakeErrRpt>>
    gas_brake_err_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::ThrottleRpt>> throttle_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::ThrottleSensorRpt>>
    throttle_sensor_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::SteeringInitRpt>>
    steering_init_rpt_sub_;
  std::unique_ptr<message_filters::Subscriber<paravan_msgs::msg::GasBrakeInitRpt>>
    gas_brake_init_rpt_sub_;
  std::unique_ptr<message_filters::Synchronizer<ParavanRptSyncPolicy>> paravan_rpt_sync_;
  rclcpp::Subscription<paravan_msgs::msg::VehicleRpt>::SharedPtr vehicle_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::SystemRpt>::SharedPtr system_rpt_sub_;
  rclcpp::Subscription<paravan_msgs::msg::GearRpt>::SharedPtr gear_rpt_sub_;

  /* publishers */
  // To Paravan
  rclcpp::Publisher<paravan_msgs::msg::GasBrakeCmd>::SharedPtr gas_brake_cmd_pub_;
  rclcpp::Publisher<paravan_msgs::msg::SteeringCmd>::SharedPtr steering_cmd_pub_;
  rclcpp::Publisher<paravan_msgs::msg::GearCmd>::SharedPtr gear_cmd_pub_;
  rclcpp::Publisher<paravan_msgs::msg::ShutdownCmd>::SharedPtr shutdown_cmd_pub_;
  rclcpp::Publisher<paravan_msgs::msg::SystemCmd>::SharedPtr system_cmd_pub_;

  // To Autoware
  rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::ControlModeReport>::SharedPtr
    control_mode_pub_;
  rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::VelocityReport>::SharedPtr vehicle_twist_pub_;
  rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::SteeringReport>::SharedPtr
    steering_status_pub_;
  rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::GearReport>::SharedPtr gear_status_pub_;
  rclcpp::Publisher<tier4_vehicle_msgs::msg::ActuationStatusStamped>::SharedPtr
    actuation_status_pub_;
  rclcpp::Publisher<tier4_vehicle_msgs::msg::SteeringWheelStatusStamped>::SharedPtr
    steering_wheel_status_pub_;
  rclcpp::Publisher<tier4_api_msgs::msg::DoorStatus>::SharedPtr door_status_pub_;
  rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::Engage>::SharedPtr vehicle_engage_pub_;

  /* timed message publishers */
  rclcpp::TimerBase::SharedPtr vehicle_cmds_timer_;  // publish SteeringCmd and GasBrakeCmd
  rclcpp::TimerBase::SharedPtr shutdown_cmd_timer_;  // publish ShutdownCmd if necessary
  rclcpp::TimerBase::SharedPtr power_timer_;         // check if paravan system is ON

  /* ros param */
  std::string base_frame_id_;
  double wheel_base_;                       // [m]
  double steering_to_wheel_angle_ratio_;    // convert paravan steering value to wheel angle
  double wheel_angle_to_tire_angle_ratio_;  // convert wheel angle to tire angle
  double emergency_brake_;                  // brake command when emergency [m/s^2]
  double max_throttle_;                     // max throttle [0~1]
  double max_brake_;                        // max brake [0~1]
  double power_timeout_sec_;                // paravan device is consider off if no paravan message is received for some time
  double command_timeout_sec_;              // autoware vehicle commands timeout
  bool simulation_;                         // in simulation mode, ignore some errors/timeouts
  bool feedback_only_;                      // in feedback only mode, no commands is emitted (for calibration with outside controller)

  // parameters used for override detetion (UNUSED)
  double override_detection_steering_min_diff_;
  double override_detection_brake_min_diff_;

  /* paravan internal state */
  struct ParavanState
  {
    bool is_power_on = false;     // whether paravan system seems to be running
    bool is_initialized = false;  // whether paravan system is initialized
    bool has_error = false;
    bool is_ignition_active = false;
    bool is_controller_active = false;
    bool is_release_mode_active = false;
    bool is_gb_neutral_position_active = false;
    bool is_emergency_brake_active = false;
    bool is_low_brake_active = false;
    bool is_magnetic_clutch_engaged = false;
    bool is_reset_required = false;

    // used to detect when parvan system is OFF
    // initialize with RCL_ROS_TIME to avoid strange bug when comparing time: "can't subtract times with different time sources [1 != 2]"
    rclcpp::Time last_rpt_received_time{0, 0, RCL_ROS_TIME};
    // paravan may appear initialized right after it is turned on -> need to wait a little
    rclcpp::Time power_on_time{0, 0, RCL_ROS_TIME};

    // // latest reports
    paravan_msgs::msg::SteeringRpt::ConstSharedPtr steering_rpt_ptr;
    paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr gas_brake_rpt_ptr;
    paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr steering_err_rpt_ptr;
    paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr gas_brake_err_rpt_ptr;
    paravan_msgs::msg::ThrottleRpt::ConstSharedPtr throttle_rpt_ptr;
    paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr throttle_sensor_rpt_ptr;
    paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr steering_init_rpt_ptr;
    paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr gas_brake_init_rpt_ptr;
    paravan_msgs::msg::VehicleRpt::ConstSharedPtr vehicle_rpt_ptr;
    paravan_msgs::msg::SystemRpt::ConstSharedPtr system_rpt_ptr;
    paravan_msgs::msg::GearRpt::ConstSharedPtr gear_rpt_ptr;
  } paravan_;

  bool autoware_vehicle_engage_ = false;
  bool autoware_emergency_ = false;
  rclcpp::Time control_cmd_received_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time actuation_cmd_received_time_{0, 0, RCL_ROS_TIME};

  vehicle_info_util::VehicleInfo vehicle_info_;

  // Service
  tier4_api_utils::Service<tier4_external_api_msgs::srv::SetDoor>::SharedPtr srv_;

  /* input msgs */
  tier4_vehicle_msgs::msg::ActuationCommandStamped::ConstSharedPtr actuation_cmd_ptr_;
  autoware_auto_control_msgs::msg::AckermannControlCommand::ConstSharedPtr control_cmd_ptr_;
  autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand::ConstSharedPtr turn_indicators_cmd_ptr_;
  autoware_auto_vehicle_msgs::msg::HazardLightsCommand::ConstSharedPtr hazard_lights_cmd_ptr_;
  autoware_auto_vehicle_msgs::msg::GearCommand::ConstSharedPtr gear_cmd_ptr_;

  /* callbacks */
  // from autoware
  void callbackActuationCmd(
    const tier4_vehicle_msgs::msg::ActuationCommandStamped::ConstSharedPtr msg);
  void callbackControlCmd(
    const autoware_auto_control_msgs::msg::AckermannControlCommand::ConstSharedPtr msg);
  void callbackEmergencyCmd(
    const tier4_vehicle_msgs::msg::VehicleEmergencyStamped::ConstSharedPtr msg);
  void callbackGearCmd(const autoware_auto_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg);
  void callbackTurnIndicatorsCommand(
    const autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand::ConstSharedPtr msg);
  void callbackHazardLightsCommand(
    const autoware_auto_vehicle_msgs::msg::HazardLightsCommand::ConstSharedPtr msg);
  void callbackEngage(const autoware_auto_vehicle_msgs::msg::Engage::ConstSharedPtr msg);
  // from paravan
  void callbackParavanRpt(
    const paravan_msgs::msg::SteeringRpt::ConstSharedPtr steering_rpt_ptr,
    const paravan_msgs::msg::GasBrakeRpt::ConstSharedPtr gas_brake_rpt_ptr,
    const paravan_msgs::msg::SteeringErrRpt::ConstSharedPtr steering_err_rpt_ptr,
    const paravan_msgs::msg::GasBrakeErrRpt::ConstSharedPtr gas_brake_err_rpt_ptr,
    const paravan_msgs::msg::ThrottleRpt::ConstSharedPtr throttle_rpt_ptr,
    const paravan_msgs::msg::ThrottleSensorRpt::ConstSharedPtr throttle_sensor_rpt_ptr,
    const paravan_msgs::msg::SteeringInitRpt::ConstSharedPtr steering_init_rpt_ptr,
    const paravan_msgs::msg::GasBrakeInitRpt::ConstSharedPtr gas_brake_init_rpt_ptr);
  void callbackVehicleRpt(const paravan_msgs::msg::VehicleRpt::ConstSharedPtr msg);
  void callbackSystemRpt(const paravan_msgs::msg::SystemRpt::ConstSharedPtr msg);
  void callbackGearRpt(const paravan_msgs::msg::GearRpt::ConstSharedPtr msg);

  /*  timed callbacks */
  void publishVehicleCmds();
  void publishShutdownCmd();
  void updatePowerState();

  /* error checker */
  bool hasError();
  bool hasSteeringError();
  bool hasGasBrakeError();
  bool hasThrottleError();

  /* utils */
  int32_t toAutowareShiftReportValue(const paravan_msgs::msg::GearRpt& gear);
  uint8_t toParavanGearRptValue(const autoware_auto_vehicle_msgs::msg::GearCommand& gear);
};


class Paravan_reportPub : public rclcpp::Node{
  public:
    Paravan_reportPub();
  private:
    size_t count_;
    std_msgs::msg::Header header;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::ControlModeReport>::SharedPtr control_mode_pub_;
    rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::VelocityReport>::SharedPtr vehicle_twist_pub_;
    rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_status_pub_;
    rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::GearReport>::SharedPtr gear_status_pub_;
    rclcpp::Publisher<tier4_vehicle_msgs::msg::ActuationStatusStamped>::SharedPtr actuation_status_pub_;
    rclcpp::Publisher<tier4_vehicle_msgs::msg::SteeringWheelStatusStamped>::SharedPtr steering_wheel_status_pub_;
    rclcpp::Publisher<tier4_api_msgs::msg::DoorStatus>::SharedPtr door_status_pub_;
    rclcpp::Publisher<autoware_auto_vehicle_msgs::msg::Engage>::SharedPtr vehicle_engage_pub_;
    void timer_callback();
};
}
