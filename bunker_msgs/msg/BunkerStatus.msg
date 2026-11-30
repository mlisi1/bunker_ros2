std_msgs/Header header

# control_mode values (CAN 0x211)
uint8 CONTROL_MODE_STANDBY = 0
uint8 CONTROL_MODE_CAN = 1
uint8 CONTROL_MODE_UART = 2
uint8 CONTROL_MODE_RC = 3

# error_code bits (CAN 0x211)
uint16 ERROR_BATTERY_FAULT = 1
uint16 ERROR_BATTERY_WARNING = 2
uint16 ERROR_RC_SIGNAL_LOSS = 4
uint16 ERROR_MOTOR1_COMM = 8
uint16 ERROR_MOTOR2_COMM = 16
uint16 ERROR_MOTOR3_COMM = 32
uint16 ERROR_MOTOR4_COMM = 64
uint16 ERROR_MOTOR_DRIVER = 256
uint16 ERROR_HL_COMM = 512

# light modes (CAN 0x231)
uint8 LIGHT_CONST_OFF = 0
uint8 LIGHT_CONST_ON = 1
uint8 LIGHT_BREATH = 2
uint8 LIGHT_CUSTOM = 3

# motion state (CAN 0x221)
float64 linear_velocity
float64 angular_velocity

# base state (CAN 0x211)
uint8 vehicle_state
uint8 control_mode
uint16 error_code
float64 battery_voltage

# command gate (bunker_base): rc_connected = system and RC frames fresh and ERROR_RC_SIGNAL_LOSS clear;
# commands_enabled = /cmd_vel is forwarded to the base (always, unless safe_mode is on and the RC is off)
bool safe_mode
bool rc_connected
bool commands_enabled

# motor state: the drivers that have reported, in motor_id order (see BunkerActuatorState.motor_id);
# all zeros until the first driver frame (CAN 0x251-0x258 / 0x261-0x268)
BunkerActuatorState[2] actuator_states

# per-track odometers (CAN 0x311): cumulative distance since the base powered on [m], as the base reports it
float64 left_odometer
float64 right_odometer

# lights (CAN 0x231)
bool light_cmd_ctrl_enabled
uint8 front_light_mode
uint8 front_light_custom
uint8 rear_light_mode
uint8 rear_light_custom
