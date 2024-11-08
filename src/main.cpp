#include <cstdio>

#include "controller.hpp"

LogMsg Controller::log_msg;
DynamixelStateMsg Controller::state_msg;
rcl_publisher_t Controller::state_publisher;
rcl_publisher_t Controller::log_publisher;
uint8_t Controller::current_op_mode;
const uint8_t Controller::PAN_ID;
const uint8_t Controller::TILT_ID;
DynamixelShield Controller::dxl;
LimitsMap Controller::motor_limits;

Controller controller;

void
setup()
{
  // For Uno, Nano, Mini, and Mega, use UART port of DYNAMIXEL Shield to debug.
  DEBUG_SERIAL.begin(115200);
  set_microros_serial_transports(Serial);

  controller.rclc_init();
  controller.log_pub_setup();
  controller.create_service();
  controller.subscriber_setup();
  controller.state_pub_setup();
  controller.create_timer();
  controller.init_executor();
  Controller::dxl_setup();
  Controller::init_led();
  RCSOFTCHECK(rmw_uros_sync_session(1000));
}

void
loop()
{
  // put your main code here, to run repeatedly:
  delay(100);
  controller.spin();
}
