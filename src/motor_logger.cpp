#include "motor_logger.hpp"
#include <rosidl_runtime_c/string_functions.h>

MotorLogger::MotorLogger(rcl_interfaces__msg__Log* msg)
  : ErrorLogger{ msg }
{
}

void
MotorLogger::assign_level()
{
  log_msg->level = 40;
}

void
MotorLogger::assign_line()
{
  log_msg->line = 9;
}

void
MotorLogger::assign_function()
{
  rosidl_runtime_c__String__assign(
    &log_msg->function,
    "Controller::default_motor_config(const uint8_t dxl_id)");
}

void
MotorLogger::assign_name()
{
  rosidl_runtime_c__String__assign(&log_msg->name,
                                   "Default motor config error");
}

void
MotorLogger::assign_msg()
{
  rosidl_runtime_c__String__assign(
    &log_msg->msg,
    "An error occurred while trying to contact one of the motors");
}
