#ifndef LOG_MESSAGE_BUILDER_HPP
#define LOG_MESSAGE_BUILDER_HPP

#include <rcl_interfaces/msg/log.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

class ErrorLogger
{
public:
  virtual ~ErrorLogger() = default;
  explicit ErrorLogger(rcl_interfaces__msg__Log* msg);
  void assign_fields();

protected:
  rcl_interfaces__msg__Log* log_msg;

  virtual void assign_level() = 0;
  virtual void assign_line() = 0;
  virtual void assign_function() = 0;
  virtual void assign_name() = 0;
  virtual void assign_msg() = 0;

private:
  void assign_file() const;
  void assign_stamp() const;
};

#endif // LOG_MESSAGE_BUILDER_HPP