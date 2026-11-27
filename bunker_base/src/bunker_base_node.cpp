/*
 * bunker_base_node.cpp
 *
 * Created on: 3 2, 2022 16:41
 * Description:
 *
 * Copyright (c) 2021 Agilex Robot Pte. Ltd.
 */

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "bunker_base/bunker_base_ros.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto robot = std::make_shared<westonrobot::BunkerBaseRos>("bunker");
  if (!robot->Initialize()) {
    rclcpp::shutdown();
    return 1;
  }
  // publishes from a timer, /cmd_vel from the subscription; returns on Ctrl-C / SIGTERM
  rclcpp::spin(robot);
  rclcpp::shutdown();
  return 0;
}
