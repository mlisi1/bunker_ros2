/*
 * bunker_base_ros.hpp
 *
 * Created on: 3 2, 2022 16:41
 * Description:
 *
 * Copyright (c) 2022 Agilex Robot Pte. Ltd.
 */

#ifndef BUNKER_BASE_ROS_HPP
#define BUNKER_BASE_ROS_HPP

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ugv_sdk/mobile_robot/bunker_robot.hpp"
#include "bunker_base/bunker_messenger.hpp"

namespace westonrobot {
class BunkerBaseRos : public rclcpp::Node {
 public:
  BunkerBaseRos(std::string node_name);

  // detects the CAN protocol, connects, enables commanded mode and starts the publish timer;
  // false if any of it fails. Then spin the node.
  bool Initialize();

 private:
  std::string port_name_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string odom_topic_name_;
  bool publish_tf_ = false;
  bool safe_mode_ = false;
  bool is_bunker_mini_ = false;
  int control_rate_ = 50;
  OdomCovariance odom_cov_;

  std::shared_ptr<BunkerRobot> robot_;
  std::unique_ptr<BunkerMessenger<BunkerRobot>> messenger_;
  rclcpp::TimerBase::SharedPtr timer_;

  void LoadParameters();
};
}  // namespace westonrobot

#endif /* BUNKER_BASE_ROS_HPP */
