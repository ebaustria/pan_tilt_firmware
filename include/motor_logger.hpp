#ifndef MOTOR_LOG_BUILDER_HPP
#define MOTOR_LOG_BUILDER_HPP

#include "error_logger.hpp"

class MotorLogger final : public ErrorLogger
{
public:
  explicit MotorLogger(rcl_interfaces__msg__Log* msg);
  void assign_level() override;
  void assign_line() override;
  void assign_function() override;
  void assign_name() override;
  void assign_msg() override;
};

#endif // MOTOR_LOG_BUILDER_HPP