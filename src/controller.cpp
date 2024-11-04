#include "controller.hpp"
#include "error_handling.hpp"
#include "motor_logger.hpp"
#include "op_mode_logger.hpp"
#include <rcl/error_handling.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <rosidl_runtime_c/string_functions.h>

Controller::Controller()
{
  current_op_mode = OP_POSITION;
  motor_limits[PAN_ID] = { 90.f, 270.f };
  motor_limits[TILT_ID] = { 152.f, 300.f };
}

void
Controller::default_motor_config(const uint8_t dxl_id)
{
  const bool communication_status = dxl.ping(dxl_id);
  if (communication_status) {
    // Turn off torque when configuring items in EEPROM area
    dxl.torqueOff(dxl_id);
    dxl.setOperatingMode(dxl_id, OP_POSITION);
    dxl.torqueOn(dxl_id);
  } else {
    MotorLogger logger{ &log_msg };
    logger.assign_fields();
    RCSOFTCHECK(rcl_publish(&log_publisher, &log_msg, nullptr));
    error_loop();
  }
}

void
Controller::dxl_setup()
{
  // Set Port baudrate to 57600bps. This has to match with DYNAMIXEL baudrate.
  dxl.begin(57600);
  // Set Port Protocol Version. This has to match with DYNAMIXEL protocol
  // version.
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  default_motor_config(PAN_ID);
  default_motor_config(TILT_ID);
}

void
Controller::rclc_init()
{
  allocator = rcl_get_default_allocator();

  // create init_options
  RCCHECK(rclc_support_init(&support, 0, nullptr, &allocator));

  // create node
  RCCHECK(rclc_node_init_default(&node, "pan_tilt_node", "", &support));
}

void
Controller::init_led()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  delay(2000);
}

void
Controller::create_service()
{
  RCCHECK(rclc_service_init_default(
    &service,
    &node,
    ROSIDL_GET_SRV_TYPE_SUPPORT(dxl_msgs, srv, OpMode),
    "/operating_mode"));
}

void
Controller::subscriber_setup()
{
  // TODO Probably not needed
  rosidl_runtime_c__String__Sequence__init(&cmd_msg.joint_names, NUM_MOTORS);
  // rosidl_runtime_c__float32__Sequence__init(&cmd_msg.current, NUM_MOTORS);
  // rosidl_runtime_c__float32__Sequence__init(&cmd_msg.position, NUM_MOTORS);
  // rosidl_runtime_c__float32__Sequence__init(&cmd_msg.velocity, NUM_MOTORS);

  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(trajectory_msgs, msg, JointTrajectory),
    "/ros2_pan_tilt_controller/joint_trajectory"));
}

void
Controller::log_pub_setup() const
{
  rosidl_runtime_c__String__init(&log_msg.file);
  rosidl_runtime_c__String__init(&log_msg.function);
  rosidl_runtime_c__String__init(&log_msg.msg);
  rosidl_runtime_c__String__init(&log_msg.name);

  RCCHECK(rclc_publisher_init_default(
    &log_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(rcl_interfaces, msg, Log),
    "/rosout"));
}

void
Controller::state_pub_setup() const
{
  rosidl_runtime_c__String__init(&state_msg.header.frame_id);
  rosidl_runtime_c__String__Sequence__init(&state_msg.name, NUM_MOTORS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.effort, NUM_MOTORS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.position, NUM_MOTORS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.velocity, NUM_MOTORS);

  RCCHECK(rclc_publisher_init_default(
    &state_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/joint_states"));
}

void
Controller::create_timer()
{
  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(300),
    reinterpret_cast<rcl_timer_callback_t>(&Controller::timer_callback)));
}

void
Controller::init_executor()
{
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber, &cmd_msg, &subscription_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_service(
    &executor, &service, &mode_req, &mode_res, service_callback));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
}

void
Controller::stop_motor(const uint8_t id)
{
  dxl.setGoalVelocity(id, ZERO, UNIT_RPM);
}

bool
Controller::is_limit_exceeded(const uint8_t id, const float vel)
{
  const float cur_pos = dxl.getPresentPosition(id, UNIT_DEGREE);
  const MotorLimits limits_for_motor = motor_limits[id];

  const bool lower_lim_exceeded = cur_pos <= limits_for_motor.lower;
  const bool upper_lim_exceeded = cur_pos >= limits_for_motor.upper;

  return (lower_lim_exceeded && vel < ZERO) ||
         (upper_lim_exceeded && vel > ZERO);
}

void
Controller::stop_if_limits_exceeded()
{
  for (uint8_t id = PAN_ID; id <= TILT_ID; ++id) {
    if (is_limit_exceeded(id, dxl.getPresentVelocity(id, UNIT_RPM))) {
      stop_motor(id);
    }
  }
}

void
Controller::timer_callback(const rcl_timer_t* timer,
                           const int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);
  if (timer != nullptr) {
    stop_if_limits_exceeded();
    set_state_values(PAN_ID);
    set_state_values(TILT_ID);
    RCSOFTCHECK(rcl_publish(&state_publisher, &state_msg, nullptr));
  }
}

void
Controller::handle_velocity_command(
  const rosidl_runtime_c__String__Sequence& joint_names,
  const rosidl_runtime_c__double__Sequence& velocities)
{
  for (size_t index = 0; index < NUM_MOTORS; ++index) {
    const uint8_t id = extract_id_from_string_sequence(joint_names, index);
    const auto vel = static_cast<float>(velocities.data[index]);

    if (is_limit_exceeded(id, vel)) {
      stop_motor(id);
      continue;
    }

    dxl.setGoalVelocity(id, vel, UNIT_RPM);
  }
}

double
Controller::convert_to_degrees(const double radians)
{
  return radians * 180 / M_PI;
}

double
Controller::convert_to_radians(const float degrees)
{
  return degrees * M_PI / 180;
}

uint8_t
Controller::extract_id_from_string_sequence(
  const rosidl_runtime_c__String__Sequence& joint_names,
  const uint8_t index)
{
  // strcmp( argc[i], "&") == 0
  if (strcmp(joint_names.data[index].data, "pan_joint") == 0) {
    return PAN_ID;
  }
  return TILT_ID;
}

void
Controller::handle_position_command(
  const rosidl_runtime_c__String__Sequence& joint_names,
  const rosidl_runtime_c__double__Sequence& positions)
{
  for (uint8_t index = 0; index < NUM_MOTORS; ++index) {
    uint8_t id = extract_id_from_string_sequence(joint_names, index);
    const double pos = positions.data[index];

    auto pos_degrees = static_cast<float>(convert_to_degrees(pos));

    const MotorLimits limits_for_motor = motor_limits[id];

    if (pos_degrees < limits_for_motor.lower) {
      pos_degrees = limits_for_motor.lower;
    } else if (pos_degrees > limits_for_motor.upper) {
      pos_degrees = limits_for_motor.upper;
    }

    dxl.setGoalPosition(id, pos_degrees, UNIT_DEGREE);
  }
}

void
Controller::subscription_callback(const void* msgin)
{
  const auto* cmd_msg = static_cast<const DynamixelCmdMsg*>(msgin);
  const rosidl_runtime_c__String__Sequence joint_names = cmd_msg->joint_names;

  const rosidl_runtime_c__double__Sequence currents =
    cmd_msg->points.data[0].effort;
  const rosidl_runtime_c__double__Sequence positions =
    cmd_msg->points.data[0].positions;
  const rosidl_runtime_c__double__Sequence velocities =
    cmd_msg->points.data[0].velocities;

  // TODO Check if message values are actually filled.
  if (current_op_mode == OP_VELOCITY) {
    handle_velocity_command(joint_names, velocities);
    return;
  }
  if (current_op_mode == OP_POSITION) {
    handle_position_command(joint_names, positions);
    return;
  }
  if (current_op_mode == OP_EXTENDED_POSITION) {
    for (uint8_t index = 0; index < NUM_MOTORS; ++index) {
      // TODO Do something here.
    }
    return;
  }
  if (current_op_mode == OP_PWM) {
    for (uint8_t index = 0; index < NUM_MOTORS; ++index) {
      const auto cur = static_cast<float>(currents.data[index]);
      dxl.setGoalPWM(
        extract_id_from_string_sequence(joint_names, index), cur, UNIT_PERCENT);
    }
  }
}

void
Controller::service_callback(const void* req, void* res)
{
  const auto* req_in = (OpModeRequest*)req;
  auto* res_in = static_cast<OpModeResponse*>(res);

  const uint8_t mode = req_in->mode;
  const bool pan_success = set_op_mode(PAN_ID, mode);
  const bool tilt_success = set_op_mode(TILT_ID, mode);
  const bool success = pan_success && tilt_success;

  if (success) {
    current_op_mode = mode;
  }

  res_in->success = success;
  res_in->new_mode = current_op_mode;
}

void
Controller::set_state_values(const uint8_t id)
{
  const auto frame_id = "base_link";
  const auto name = id == PAN_ID ? "pan_joint" : "tilt_joint";
  const int index = id == PAN_ID ? 0 : 1;

  rosidl_runtime_c__String__assign(&state_msg.header.frame_id, frame_id);
  rosidl_runtime_c__String__assign(&state_msg.name.data[index], name);
  state_msg.header.stamp.sec = 0;
  state_msg.header.stamp.nanosec = 0;

  const float pos = dxl.getPresentPosition(id, UNIT_DEGREE);
  state_msg.position.data[index] = convert_to_radians(pos);
  // TODO Which unit does MoveIt expect?
  state_msg.velocity.data[index] = dxl.getPresentVelocity(id, UNIT_RPM);
}

bool
Controller::set_op_mode(const uint8_t dxl_id, const uint8_t op_mode)
{
  bool result = false;

  if (op_mode == OP_CURRENT || op_mode == OP_CURRENT_BASED_POSITION) {
    OpModeLogger logger{ &log_msg };
    logger.assign_fields();
    RCSOFTCHECK(rcl_publish(&log_publisher, &log_msg, nullptr));
  }

  const bool torque_off = dxl.torqueOff(dxl_id);
  const bool op_mode_changed = dxl.setOperatingMode(dxl_id, op_mode);
  const bool torque_on = dxl.torqueOn(dxl_id);

  result = torque_off && op_mode_changed && torque_on;
  return result;
}

void
Controller::spin()
{
  RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}
