#ifndef CONTROLLER_HPP
#define CONTROLLER_HPP

#include <map>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

// #include <dxl_msgs/msg/dynamixel_cmd.h>
#include <dxl_msgs/msg/dynamixel_state.h>
#include <dxl_msgs/srv/op_mode.h>
#include <rcl_interfaces/msg/log.h>
#include <trajectory_msgs/msg/joint_trajectory.h>
#include <sensor_msgs/msg/joint_state.h>

#include "error_handling.hpp"
#include "motor_logger.hpp"
#include "op_mode_logger.hpp"
#include <Dynamixel2Arduino.h>
#include <DynamixelShield.h>

#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_MEGA2560)
#include <SoftwareSerial.h>
SoftwareSerial soft_serial(7, 8); // DYNAMIXELShield UART RX/TX
#define DEBUG_SERIAL soft_serial
#elif defined(ARDUINO_SAM_DUE) || defined(ARDUINO_SAM_ZERO)
#define DEBUG_SERIAL SerialUSB
#else
#define DEBUG_SERIAL Serial
#endif

#define RCCHECK(fn)                                                            \
  {                                                                            \
    rcl_ret_t temp_rc = fn;                                                    \
    if ((temp_rc != RCL_RET_OK)) {                                             \
      error_loop();                                                            \
    }                                                                          \
  }
#define RCSOFTCHECK(fn)                                                        \
  {                                                                            \
    rcl_ret_t temp_rc = fn;                                                    \
    if ((temp_rc != RCL_RET_OK)) {                                             \
    }                                                                          \
  }

struct MotorLimits
{
  float lower;
  float upper;
};

typedef std::map<uint8_t, MotorLimits> LimitsMap;
typedef trajectory_msgs__msg__JointTrajectory DynamixelCmdMsg;
typedef sensor_msgs__msg__JointState DynamixelStateMsg;
typedef dxl_msgs__srv__OpMode_Response OpModeResponse;
typedef dxl_msgs__srv__OpMode_Request OpModeRequest;
typedef rcl_interfaces__msg__Log LogMsg;

using namespace ControlTableItem;

class Controller
{
public:
  Controller();
  static void default_motor_config(uint8_t dxl_id);
  static void dxl_setup();
  static void init_led();
  void rclc_init();
  void create_service();
  void subscriber_setup();
  void log_pub_setup() const;
  void state_pub_setup() const;
  void create_timer();
  void init_executor();
  void spin();
  static void stop_motor(uint8_t id);
  static bool is_limit_exceeded(uint8_t id, float vel);
  static void stop_if_limits_exceeded();
  static void handle_velocity_command(
    const rosidl_runtime_c__String__Sequence& ids,
    const rosidl_runtime_c__double__Sequence& velocities);
  static void handle_position_command(
    const rosidl_runtime_c__String__Sequence& ids,
    const rosidl_runtime_c__double__Sequence& positions);
  static void timer_callback(const rcl_timer_t* timer, int64_t last_call_time);
  static void subscription_callback(const void* msgin);
  static void service_callback(const void* req, void* res);
  static void set_state_values(uint8_t id);
  static bool set_op_mode(uint8_t dxl_id, uint8_t op_mode);
  static float convert_to_degrees(float radians);
  static double convert_to_radians(float degrees);
  static uint8_t extract_id_from_string_sequence(
    const rosidl_runtime_c__String__Sequence& ids,
    uint8_t index);

private:
  rcl_subscription_t subscriber;
  static rcl_publisher_t state_publisher;
  static rcl_publisher_t log_publisher;
  rcl_service_t service;
  rclc_executor_t executor;
  rclc_support_t support;
  rcl_allocator_t allocator;
  rcl_node_t node;
  rcl_timer_t timer;
  OpModeResponse mode_res;
  OpModeRequest mode_req;
  DynamixelCmdMsg cmd_msg;
  static LogMsg log_msg;
  static DynamixelStateMsg state_msg;
  static constexpr float DXL_PROTOCOL_VERSION = 2.0;
  static constexpr float ZERO = 0.f;
  static constexpr uint8_t PAN_ID = 1;
  static constexpr uint8_t TILT_ID = 2;
  static constexpr size_t NUM_MOTORS = 2;
  static uint8_t current_op_mode;
  static DynamixelShield dxl;
  static LimitsMap motor_limits;
};

#endif // CONTROLLER_HPP