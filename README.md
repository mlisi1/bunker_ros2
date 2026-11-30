# ROS2 Packages for Bunker Mobile Robot

## Packages

This repository contains minimal packages to control the bunker robot using ROS. 

* bunker_base: a ROS wrapper around [ugv_sdk](https://github.com/westonrobot/ugv_sdk) to monitor and control the bunker robot
* bunker_msgs: bunker related message definitions

## This fork (mlisi1/bunker_ros2, branch `dev`)

Needs [mlisi1/ugv_sdk](https://github.com/mlisi1/ugv_sdk) branch `dev` (the actuator slots and the motion state stamp).
Changes from upstream `jazzy`:

- `/bunker_status`: both drivers. The Bunker Pro's drivers report on CAN 0x252/0x253 (`motor_id` 1 and 2); upstream
  showed only one. `actuator_states[i].motor_id` says which driver a slot holds.
- `publish_tf` (default **false**): the `odom_frame -> base_frame` TF from the track odometry. Off because on a robot
  with a localization stack the EKF owns that transform.
- `/odom`: covariance (pose growing with distance driven and angle turned, fixed twist; `odom_cov.linear_vel_var`,
  `odom_cov.angular_vel_var`, `odom_cov.pos_drift_per_m`, `odom_cov.yaw_drift_per_rad`), stamped with the CAN frame's
  arrival time, integrated once per motion frame.
- `/bunker_rc_state` (`bunker_msgs/BunkerRCState`, now with a header): RC switches, sticks, knob `var_a`.
- `/bunker_status` also carries the per-track odometers (CAN 0x311, metres since power-on), the light state (0x231: sent by the controller, but the Bunker Pro has no lights),
  the `control_mode`/`error_code` constants, and the command gate (`safe_mode`, `rc_confirmed`, `commands_enabled`, `command_gate`).
- `safe_mode` (default false): `/cmd_vel` reaches the base only once the RC transmitter has proven to be live. The
  Bunker Pro doesn't report the RC link on CAN: with the transmitter off it still sends an RC frame (switches up,
  sticks centred) and no error; when the link drops it latches error 0x0004 and freezes the last RC values. So the
  RC counts as live only after its reading changes (flick SWB to RC and back, or move a stick) while the status/RC
  frames are fresh and 0x0004 is clear. Stale frames or 0x0004 reset that; then one zero command is sent and
  `/cmd_vel` is ignored until a new change. `command_gate` in `/bunker_status` says why it is blocked. With the RC
  on, the base's SWB switch still decides who drives.
  **Limit:** with SWB in CAN the base ignores the RC, so turning the transmitter off then sets no error and leaves
  the RC frame unchanged: that is not detected and `/cmd_vel` stays enabled. Safe mode catches an RC that was never
  turned on and an RC lost while SWB is in RC.
- A timer at `control_rate` (default 50 Hz) + `rclcpp::spin`: Ctrl-C stops the node. `simulated_robot` removed.

Parameters: `port_name` (can0), `odom_frame` (odom), `base_frame` (base_link), `odom_topic_name` (odom), `publish_tf`
(false), `safe_mode` (false), `control_rate` (50), `is_bunker_mini` (false), `odom_cov.*`.

## Supported Hardware

* Bunker
* Bunker_mini
* Bunker pro
 

## Basic usage of the ROS packages

1. Clone the packages into your colcon workspace and compile

    (the following instructions assume your catkin workspace is at: ~/ros2_ws/src)

    ```
    $ mkdir -p ~/ros2_ws/src
    $ cd ~/ros2_ws/src
    $ git clone -b dev https://github.com/mlisi1/ugv_sdk.git
    $ git clone -b dev https://github.com/mlisi1/bunker_ros2.git
    $ cd ..
    $ colcon build
    ```
2. Setup CAN-To-USB adapter

* Enable gs_usb kernel module(If you have already added this module, you do not need to add it)
    ```
    $ sudo modprobe gs_usb
    ```
    
* first time use bunker-ros2 package
   ```
   $ cd ~/your_ws/src/ugv_sdk/scripts/
   $ bash setup_can2usb.bash
   ```
   
* if not the first time use bunker-ros2 package(Run this command every time you turn off the power) 
   ```
   $ cd ~/ros2_ws/src/ugv_sdk/scripts/
   $ bash bringup_can2usb_500k.bash
   ```
   
* Testing command
    ```
    # receiving data from can0
    $ candump can0
    ```
3. Launch ROS nodes
 
* Start the base node for the Bunker robot

    ```
    $ ros2 launch bunker_base bunker_base.launch.py
    ```

* Then you can send command to the robot
    ```
    $ ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "linear:
    x: 0.0
    y: 0.0
    z: 0.0
    angular:
    x: 0.0
    y: 0.0
    z: 0.0" 

    ```
**SAFETY PRECAUSION**: 

Always have your remote controller ready to take over the control whenever necessary. 
