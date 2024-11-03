#include "error_logger.hpp"
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

ErrorLogger::ErrorLogger(rcl_interfaces__msg__Log* msg)
  : log_msg{ msg }
{
}

void
ErrorLogger::assign_fields()
{
  assign_file();
  assign_stamp();
  assign_level();
  assign_line();
  assign_function();
  assign_name();
  assign_msg();
}

void
ErrorLogger::assign_file() const
{
  rosidl_runtime_c__String__assign(&log_msg->file,
                                   "pan_tilt_firmware/controller.cpp");
}

void
ErrorLogger::assign_stamp() const
{
  rmw_uros_sync_session(1000);
  const int64_t time_in_millis = rmw_uros_epoch_millis();
  const int32_t time_in_seconds = time_in_millis * 0.001;

  log_msg->stamp.sec = time_in_seconds;
}
