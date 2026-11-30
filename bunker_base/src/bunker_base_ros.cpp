/*
 * bunker_base_ros.cpp
 *
 * Created on: 3 2, 2022 16:41
 * Description:
 *
 * Copyright (c) 2022 Agilex Robot Pte. Ltd.
 */

#include "bunker_base/bunker_base_ros.hpp"

#include <chrono>

#include "ugv_sdk/utilities/protocol_detector.hpp"

namespace westonrobot {
BunkerBaseRos::BunkerBaseRos(std::string node_name) : rclcpp::Node(node_name) {
  this->declare_parameter("port_name", "can0");

  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "base_link");
  this->declare_parameter("odom_topic_name", "odom");
  // odom_frame -> base_frame TF from the track odometry. Off by default: on a robot with a
  // localization stack (EKF) that frame pair is owned by the EKF.
  this->declare_parameter("publish_tf", false);
  // forward /cmd_vel only while the RC transmitter is connected (see BunkerMessenger::SetSafeMode)
  this->declare_parameter("safe_mode", false);

  this->declare_parameter("is_bunker_mini", false);
  this->declare_parameter("control_rate", 50);   // publish rate [Hz]

  // odometry covariance, see OdomCovariance in bunker_messenger.hpp
  this->declare_parameter("odom_cov.linear_vel_var", odom_cov_.linear_vel_var);
  this->declare_parameter("odom_cov.angular_vel_var", odom_cov_.angular_vel_var);
  this->declare_parameter("odom_cov.pos_drift_per_m", odom_cov_.pos_drift_per_m);
  this->declare_parameter("odom_cov.yaw_drift_per_rad", odom_cov_.yaw_drift_per_rad);

  LoadParameters();
}

void BunkerBaseRos::LoadParameters() {
  port_name_ = this->get_parameter("port_name").as_string();
  odom_frame_ = this->get_parameter("odom_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();
  odom_topic_name_ = this->get_parameter("odom_topic_name").as_string();
  publish_tf_ = this->get_parameter("publish_tf").as_bool();
  safe_mode_ = this->get_parameter("safe_mode").as_bool();
  is_bunker_mini_ = this->get_parameter("is_bunker_mini").as_bool();
  control_rate_ = this->get_parameter("control_rate").as_int();
  odom_cov_.linear_vel_var = this->get_parameter("odom_cov.linear_vel_var").as_double();
  odom_cov_.angular_vel_var = this->get_parameter("odom_cov.angular_vel_var").as_double();
  odom_cov_.pos_drift_per_m = this->get_parameter("odom_cov.pos_drift_per_m").as_double();
  odom_cov_.yaw_drift_per_rad = this->get_parameter("odom_cov.yaw_drift_per_rad").as_double();

  if (control_rate_ <= 0) {
    RCLCPP_WARN(get_logger(), "control_rate %d is not > 0, using 50 Hz", control_rate_);
    control_rate_ = 50;
  }

  RCLCPP_INFO(get_logger(),
              "port %s, odom %s -> %s on '%s', publish_tf %s, safe_mode %s, %d Hz, bunker mini %s",
              port_name_.c_str(), odom_frame_.c_str(), base_frame_.c_str(),
              odom_topic_name_.c_str(), publish_tf_ ? "true" : "false",
              safe_mode_ ? "true" : "false", control_rate_,
              is_bunker_mini_ ? "true" : "false");
}

bool BunkerBaseRos::Initialize() {
  if (port_name_.find("can") == std::string::npos) {
    RCLCPP_ERROR(get_logger(), "port_name '%s' is not a CAN port", port_name_.c_str());
    return false;
  }

  ProtocolDetector detector;
  if (!detector.Connect(port_name_)) {
    RCLCPP_ERROR(get_logger(), "Cannot open %s", port_name_.c_str());
    return false;
  }
  const auto proto = detector.DetectProtocolVersion(5);
  if (proto == ProtocolVersion::AGX_V1) {
    RCLCPP_INFO(get_logger(), "Detected protocol: AGX_V1");
  } else if (proto == ProtocolVersion::AGX_V2) {
    RCLCPP_INFO(get_logger(), "Detected protocol: AGX_V2");
  } else {
    RCLCPP_ERROR(get_logger(), "Unknown protocol on %s (is the base on?)", port_name_.c_str());
    return false;
  }
  robot_ = std::make_shared<BunkerRobot>(proto);

  if (!robot_->Connect(port_name_)) {
    RCLCPP_ERROR(get_logger(), "Failed to connect to the robot on %s", port_name_.c_str());
    return false;
  }
  robot_->EnableCommandedMode();
  RCLCPP_INFO(get_logger(), "Connected to the %s on %s",
              is_bunker_mini_ ? "Bunker Mini" : "Bunker", port_name_.c_str());

  messenger_ = std::make_unique<BunkerMessenger<BunkerRobot>>(robot_, this);
  messenger_->SetOdometryFrame(odom_frame_);
  messenger_->SetBaseFrame(base_frame_);
  messenger_->SetOdometryTopicName(odom_topic_name_);
  messenger_->SetPublishTf(publish_tf_);
  messenger_->SetOdomCovariance(odom_cov_);
  messenger_->SetSafeMode(safe_mode_);
  messenger_->SetupSubscription();

  timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate_),
      [this]() { messenger_->PublishStateToROS(); });
  return true;
}
}  // namespace westonrobot
