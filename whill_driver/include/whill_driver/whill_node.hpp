// Copyright (c) 2024 WHILL, Inc.
// Released under the MIT license
// https://opensource.org/licenses/mit-license.php

/**
 * @file    whill_node.hpp
 * @brief   Definitions of the unique node that works as WHILL
 */
#ifndef WHILL_DRIVER_WHILL_NODE_H_
#define WHILL_DRIVER_WHILL_NODE_H_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <cmath>
#include "whill_msgs/msg/model_cr2_state.hpp"
#include "whill_msgs/srv/set_battery_saving.hpp"
#include "whill_msgs/srv/set_battery_voltage_out.hpp"
#include "whill_msgs/srv/set_power.hpp"
#include "whill_msgs/srv/set_speed_profile.hpp"

#include "model_cr2/whill.hpp"

namespace whill_driver
{

class WhillNode : public rclcpp::Node
{
public:
  RCLCPP_PUBLIC
  WhillNode();

  explicit WhillNode(const rclcpp::NodeOptions & options);

  RCLCPP_PUBLIC
  ~WhillNode();

private:
  void Initialize();
  std::shared_ptr<model_cr2::Whill> whill_;

  void OnStatesModelCr2Timer();
  rclcpp::TimerBase::SharedPtr states_model_cr2_timer_;
  rclcpp::Publisher<whill_msgs::msg::ModelCr2State>::SharedPtr states_model_cr2_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;

  // Odometry state
  double pose_x_{0.0};
  double pose_y_{0.0};
  double pose_theta_{0.0};
  double last_left_angle_{0.0};
  double last_right_angle_{0.0};
  bool first_update_{true};

  static constexpr double kWheelRadius = 0.132;
  static constexpr double kTrackWidth = 0.47;
  static constexpr double kAngleWrap = 65.536;   // 2^16 * 0.001 rad, 16-bit angle field range
  static constexpr double CompFactor = 2.0;       // THIS IS AN ARTIFICIAL COMPENSATION 

  void OnControllerJoy(const sensor_msgs::msg::Joy::SharedPtr joy);
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr controller_joy_sub_;

  void OnControllerCmdVel(const geometry_msgs::msg::Twist::SharedPtr cmd_vel);
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr controller_cmd_vel_sub_;

  void OnSetPowerSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetPower::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetPower::Response> response);
  rclcpp::Service<whill_msgs::srv::SetPower>::SharedPtr set_power_srv_;

  void OnSetSpeedProfileSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetSpeedProfile::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetSpeedProfile::Response> response);
  rclcpp::Service<whill_msgs::srv::SetSpeedProfile>::SharedPtr set_speed_profile_srv_;

  void OnSetBatteryVoltageOutSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetBatteryVoltageOut::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetBatteryVoltageOut::Response> response);
  rclcpp::Service<whill_msgs::srv::SetBatteryVoltageOut>::SharedPtr set_battery_voltage_out_srv_;

  void OnSetBatterySavingSrv(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<whill_msgs::srv::SetBatterySaving::Request> request,
    const std::shared_ptr<whill_msgs::srv::SetBatterySaving::Response> response);
  rclcpp::Service<whill_msgs::srv::SetBatterySaving>::SharedPtr set_battery_saving_srv_;
  std::shared_ptr<std::chrono::duration<double, std::milli>> publish_duration_=std::make_shared<std::chrono::duration<double, std::milli>>(1);
  int ConvertToWhillJoy(float raw_joy);
  bool IsOutside(uint8_t target, uint8_t end1, uint8_t end2);

  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};   // add
  static constexpr double kMaxDt = 0.5;          // add [s], reject dt above this

    // Variances (not standard deviations)
  static constexpr double kPoseCovXY   = 0.01;    // [m^2]     ~10 cm 1-sigma
  static constexpr double kPoseCovYaw  = 0.3;    // [rad^2]   ~10 deg 1-sigma
  static constexpr double kTwistCovVx  = 0.001;   // [(m/s)^2] ~3 cm/s
  static constexpr double kTwistCovVy  = 1e-6;    // robot can't slide sideways
  static constexpr double kTwistCovWz  = 0.003;   // [(rad/s)^2] ~3 deg/s
  static constexpr double kCovUnused   = 1e6;     // axes odometry can't observe
};

}  // namespace whill_driver

#endif  // WHILL_DRIVER_WHILL_NODE_H_

