/*
 * bunker_messenger.hpp
 *
 * Created on: 3 2, 2022 16:41
 * Description: Bunker state -> ROS (/bunker_status, /bunker_rc_state, odometry, optional TF),
 *              /cmd_vel -> Bunker (gated by the RC link in safe mode).
 *
 * Copyright (c) 2022 tx
 */

#ifndef BUNKER_MESSENGER_HPP
#define BUNKER_MESSENGER_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "bunker_msgs/msg/bunker_status.hpp"
#include "bunker_msgs/msg/bunker_rc_state.hpp"

#include "ugv_sdk/mobile_robot/bunker_robot.hpp"

namespace westonrobot {

// Odometry covariance. The tracks skid (most when turning), so the pose is a dead-reckoning
// estimate whose uncertainty grows with the distance driven and the angle turned.
struct OdomCovariance {
  double linear_vel_var = 0.01;     // (0.1 m/s)^2
  double angular_vel_var = 0.04;    // (0.2 rad/s)^2
  double pos_drift_per_m = 0.05;    // position std grows 5 cm per metre driven
  double yaw_drift_per_rad = 0.1;   // yaw std grows 0.1 rad per radian turned
  double unused_var = 1e6;          // z, roll, pitch, vy, vz, wx, wy: not measured
};

template <typename BunkerType>
class BunkerMessenger {
 public:
  BunkerMessenger(std::shared_ptr<BunkerType> bunker, rclcpp::Node *node)
      : bunker_(bunker), node_(node) {}

  void SetOdometryFrame(std::string frame) { odom_frame_ = frame; }
  void SetBaseFrame(std::string frame) { base_frame_ = frame; }
  void SetOdometryTopicName(std::string name) { odom_topic_name_ = name; }
  void SetPublishTf(bool publish_tf) { publish_tf_ = publish_tf; }
  void SetOdomCovariance(const OdomCovariance &cov) { cov_ = cov; }
  // Safe mode: /cmd_vel reaches the base only once the RC transmitter has proven to be live (see
  // UpdateCommandGate). Without it the base accepts CAN commands with the RC off; with the RC on, its SWB
  // switch decides who drives.
  void SetSafeMode(bool safe_mode) {
    safe_mode_ = safe_mode;
    commands_enabled_ = !safe_mode;
  }

  void SetupSubscription() {
    odom_pub_ =
        node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_name_, 50);
    status_pub_ = node_->create_publisher<bunker_msgs::msg::BunkerStatus>(
        "/bunker_status", 10);
    rc_pub_ = node_->create_publisher<bunker_msgs::msg::BunkerRCState>(
        "/bunker_rc_state", 10);

    motion_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 5,
        std::bind(&BunkerMessenger::TwistCmdCallback, this,
                  std::placeholders::_1));

    if (publish_tf_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
    }
  }

  void PublishStateToROS() {
    auto state = bunker_->GetRobotState();
    const rclcpp::Time now = node_->get_clock()->now();

    // ---- status: base + both drivers
    bunker_msgs::msg::BunkerStatus status_msg;
    status_msg.header.stamp = ToRosTime(state.time_stamp, now);

    status_msg.linear_velocity = state.motion_state.linear_velocity;
    status_msg.angular_velocity = state.motion_state.angular_velocity;

    status_msg.vehicle_state = state.system_state.vehicle_state;
    status_msg.control_mode = state.system_state.control_mode;
    status_msg.error_code = state.system_state.error_code;
    status_msg.battery_voltage = state.system_state.battery_voltage;

    UpdateCommandGate(state);
    status_msg.safe_mode = safe_mode_;
    status_msg.rc_confirmed = rc_confirmed_;
    status_msg.commands_enabled = commands_enabled_;
    status_msg.command_gate = gate_reason_;

    // per-track odometers: the base reports mm
    status_msg.left_odometer = state.odometry.left_wheel / 1000.0;
    status_msg.right_odometer = state.odometry.right_wheel / 1000.0;

    status_msg.light_cmd_ctrl_enabled = state.light_state.enable_cmd_ctrl;
    status_msg.front_light_mode = state.light_state.front_light.mode;
    status_msg.front_light_custom = state.light_state.front_light.custom_value;
    status_msg.rear_light_mode = state.light_state.rear_light.mode;
    status_msg.rear_light_custom = state.light_state.rear_light.custom_value;

    // The SDK fills the slots with the drivers that have reported, in motor_id order
    // (Bunker Pro: motor_id 1 and 2); motor_id tells which driver a slot holds.
    auto actuator = bunker_->GetActuatorState();
    const int n = std::min<int>(actuator.actuator_num,
                                static_cast<int>(status_msg.actuator_states.size()));
    for (int i = 0; i < n; ++i) {
      auto &out = status_msg.actuator_states[i];
      const auto &hs = actuator.actuator_hs_state[i];
      const auto &ls = actuator.actuator_ls_state[i];

      out.motor_id = hs.motor_id;
      out.rpm = hs.rpm;
      out.current = hs.current;
      out.pulse_count = hs.pulse_count;

      out.driver_voltage = ls.driver_voltage;
      out.driver_temperature = ls.driver_temp;
      out.motor_temperature = ls.motor_temp;
      out.driver_state = ls.driver_state;
    }
    status_pub_->publish(status_msg);

    // ---- RC transmitter
    bunker_msgs::msg::BunkerRCState rc_msg;
    rc_msg.header.stamp = status_msg.header.stamp;
    rc_msg.swa = state.rc_state.swa;
    rc_msg.swb = state.rc_state.swb;
    rc_msg.swc = state.rc_state.swc;
    rc_msg.swd = state.rc_state.swd;
    rc_msg.stick_right_v = state.rc_state.stick_right_v;
    rc_msg.stick_right_h = state.rc_state.stick_right_h;
    rc_msg.stick_left_v = state.rc_state.stick_left_v;
    rc_msg.stick_left_h = state.rc_state.stick_left_h;
    rc_msg.var_a = state.rc_state.var_a;
    rc_pub_->publish(rc_msg);

    // ---- odometry: once per new motion state frame, integrated over the frames' own interval
    if (state.motion_state_stamp == SdkTimePoint{} ||
        state.motion_state_stamp == last_motion_stamp_) {
      return;
    }
    if (last_motion_stamp_ != SdkTimePoint{}) {
      const double dt = std::chrono::duration<double>(
          state.motion_state_stamp - last_motion_stamp_).count();
      if (dt > 0.0 && dt < 0.5) {  // longer gaps (CAN dropout): don't integrate across them
        IntegrateOdometry(state.motion_state, dt);
      }
    }
    last_motion_stamp_ = state.motion_state_stamp;
    PublishOdometryToROS(state.motion_state,
                         ToRosTime(state.motion_state_stamp, now));
  }

 private:
  std::shared_ptr<BunkerType> bunker_;
  rclcpp::Node *node_;

  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_link";
  std::string odom_topic_name_ = "odom";
  bool publish_tf_ = false;
  OdomCovariance cov_;

  // command gate
  bool safe_mode_ = false;
  bool rc_confirmed_ = false;
  bool commands_enabled_ = true;
  std::string gate_reason_;
  bool have_rc_baseline_ = false;
  RcStateMessage rc_baseline_{};
  SdkTimePoint last_rc_stamp_{};
  // a system (5 Hz) or RC (50 Hz) frame older than this counts as lost
  static constexpr double kFrameTimeoutS = 0.5;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<bunker_msgs::msg::BunkerStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<bunker_msgs::msg::BunkerRCState>::SharedPtr rc_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motion_cmd_sub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // dead-reckoning pose
  double position_x_ = 0.0;
  double position_y_ = 0.0;
  double theta_ = 0.0;
  double distance_ = 0.0;      // total distance driven [m]
  double rotation_ = 0.0;      // total angle turned [rad]
  SdkTimePoint last_motion_stamp_{};

  // SDK stamps are steady_clock time points taken when the CAN frame was parsed: move them to
  // the node's clock by their age. A state that never arrived (epoch) gets the current time.
  rclcpp::Time ToRosTime(const SdkTimePoint &tp, const rclcpp::Time &now) const {
    if (tp == SdkTimePoint{}) return now;
    const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(SdkClock::now() - tp);
    return now - rclcpp::Duration(age);
  }

  static bool Fresh(const SdkTimePoint &tp) {
    return tp != SdkTimePoint{} &&
           std::chrono::duration<double>(SdkClock::now() - tp).count() < kFrameTimeoutS;
  }

  static bool SameRc(const RcStateMessage &a, const RcStateMessage &b) {
    return a.swa == b.swa && a.swb == b.swb && a.swc == b.swc && a.swd == b.swd &&
           a.stick_right_v == b.stick_right_v && a.stick_right_h == b.stick_right_h &&
           a.stick_left_v == b.stick_left_v && a.stick_left_h == b.stick_left_h && a.var_a == b.var_a;
  }

  // The base doesn't report the RC link on CAN (measured on the Bunker Pro, 2026-11-30): with the
  // transmitter off it sends the RC frame anyway (all switches up, sticks centred, counter running) and no
  // error; when the link drops it latches error 0x0004 (RC signal loss) and freezes the last RC values, and
  // the bit stays set after the RC is back. So the RC counts as live (rc_confirmed_) only after its reading
  // CHANGES (a switch flicked, a stick moved) while the system and RC frames are fresh and 0x0004 is clear:
  // a transmitter that is off, or a frozen frame, never changes. Stale frames or 0x0004 drop the
  // confirmation, and it needs a new change after that.
  // LIMIT: with SWB in CAN the base ignores the RC: turning the transmitter off then sets no error and the RC
  // frame just keeps its last values, so that case can't be detected and /cmd_vel stays enabled (checked on
  // the robot 2026-11-30). Caught: an RC never turned on, an RC lost while SWB is in RC.
  // commands_enabled_: always outside safe mode, otherwise rc_confirmed_. On the switch to blocked a zero
  // command is sent once, so a base that was moving on /cmd_vel stops.
  template <typename StateT>
  void UpdateCommandGate(const StateT &state) {
    std::string reason;
    const bool fresh = Fresh(state.system_state_stamp) && Fresh(state.rc_state_stamp);
    const bool rc_lost = state.system_state.error_code & SYSTEM_ERROR_RC_SIGNAL_LOSS_MASK;
    if (!fresh) {
      rc_confirmed_ = false;
      have_rc_baseline_ = false;
      reason = "blocked: no status/RC frames from the base";
    } else if (rc_lost) {
      rc_confirmed_ = false;
      have_rc_baseline_ = false;
      reason = "blocked: the base reports RC signal lost (error 0x0004, latched: clear it on the base)";
    } else {
      if (state.rc_state_stamp != last_rc_stamp_) {  // a new RC frame
        last_rc_stamp_ = state.rc_state_stamp;
        if (!have_rc_baseline_) {
          rc_baseline_ = state.rc_state;
          have_rc_baseline_ = true;
        } else if (!SameRc(rc_baseline_, state.rc_state)) {
          rc_confirmed_ = true;
        }
      }
      reason = rc_confirmed_ ? "enabled: RC confirmed"
                             : "blocked: waiting for the RC, flick SWB to RC and back (or move a stick)";
    }
    const bool enabled = !safe_mode_ || rc_confirmed_;
    if (!safe_mode_) reason = "enabled: safe mode off";

    if (!enabled && commands_enabled_) bunker_->SetMotionCommand(0.0, 0.0);
    commands_enabled_ = enabled;
    if (reason == gate_reason_) return;
    gate_reason_ = reason;
    if (enabled) {
      RCLCPP_INFO(node_->get_logger(), "Safe mode: /cmd_vel %s", reason.c_str());
    } else {
      RCLCPP_WARN(node_->get_logger(), "Safe mode: /cmd_vel %s", reason.c_str());
    }
  }

  void TwistCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    UpdateCommandGate(bunker_->GetRobotState());
    if (!commands_enabled_) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "Safe mode: /cmd_vel ignored (%s)", gate_reason_.c_str());
      return;
    }
    bunker_->SetMotionCommand(msg->linear.x, msg->angular.z);
  }

  void IntegrateOdometry(const MotionStateMessage &msg, double dt) {
    const double d = msg.linear_velocity * dt;
    const double d_theta = msg.angular_velocity * dt;
    const double heading = theta_ + 0.5 * d_theta;   // midpoint heading over the interval
    position_x_ += d * std::cos(heading);
    position_y_ += d * std::sin(heading);
    theta_ = std::atan2(std::sin(theta_ + d_theta), std::cos(theta_ + d_theta));
    distance_ += std::fabs(d);
    rotation_ += std::fabs(d_theta);
  }

  void PublishOdometryToROS(const MotionStateMessage &msg, const rclcpp::Time &stamp) {
    tf2::Quaternion q;
    q.setRPY(0, 0, theta_);
    const auto odom_quat = tf2::toMsg(q);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = odom_frame_;
      tf_msg.child_frame_id = base_frame_;
      tf_msg.transform.translation.x = position_x_;
      tf_msg.transform.translation.y = position_y_;
      tf_msg.transform.translation.z = 0.0;
      tf_msg.transform.rotation = odom_quat;
      tf_broadcaster_->sendTransform(tf_msg);
    }

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;

    odom_msg.pose.pose.position.x = position_x_;
    odom_msg.pose.pose.position.y = position_y_;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation = odom_quat;

    odom_msg.twist.twist.linear.x = msg.linear_velocity;
    odom_msg.twist.twist.linear.y = 0.0;
    odom_msg.twist.twist.angular.z = msg.angular_velocity;

    // 6x6 row-major, order x y z roll pitch yaw (pose) / vx vy vz wx wy wz (twist)
    const double pos_std = 0.01 + cov_.pos_drift_per_m * distance_;
    const double yaw_std = 0.01 + cov_.yaw_drift_per_rad * rotation_;
    auto &pc = odom_msg.pose.covariance;
    auto &tc = odom_msg.twist.covariance;
    for (int i = 0; i < 6; ++i) {
      pc[i * 7] = cov_.unused_var;
      tc[i * 7] = cov_.unused_var;
    }
    pc[0] = pc[7] = pos_std * pos_std;
    pc[35] = yaw_std * yaw_std;
    tc[0] = cov_.linear_vel_var;
    tc[35] = cov_.angular_vel_var;

    odom_pub_->publish(odom_msg);
  }
};
}  // namespace westonrobot

#endif /* BUNKER_MESSENGER_HPP */
