#ifndef OP_MODE_LOGGER_HPP
#define OP_MODE_LOGGER_HPP

#include "error_logger.hpp"

class OpModeLogger final : public ErrorLogger
{
public:
  explicit OpModeLogger(rcl_interfaces__msg__Log* msg);
  void assign_level() override;
  void assign_line() override;
  void assign_function() override;
  void assign_name() override;
  void assign_msg() override;
};

#endif // OP_MODE_LOGGER_HPP