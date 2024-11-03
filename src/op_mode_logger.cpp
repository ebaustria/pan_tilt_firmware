#include "op_mode_logger.hpp"
#include <rosidl_runtime_c/string_functions.h>

OpModeLogger::OpModeLogger(rcl_interfaces__msg__Log* msg)
  : ErrorLogger{ msg }
{
}

void
OpModeLogger::assign_level()
{
  log_msg->level = 40;
}

void
OpModeLogger::assign_line()
{
  log_msg->line = 193;
}

void
OpModeLogger::assign_function()
{
  rosidl_runtime_c__String__assign(
    &log_msg->function,
    "Controller::set_op_mode(uint8_t dxl_id, const uint8_t op_mode)");
}

void
OpModeLogger::assign_name()
{
  rosidl_runtime_c__String__assign(&log_msg->name, "Set op mode error");
}

void
OpModeLogger::assign_msg()
{
  rosidl_runtime_c__String__assign(
    &log_msg->msg,
    "An unsupported operating mode was requested. The Dynamixel XL-430-W250-T "
    "does not support OP_CURRENT or OP_CURRENT_BASED_POSITION.");
}
