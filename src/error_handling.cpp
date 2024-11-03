#include "error_handling.hpp"
#include <Dynamixel2Arduino.h>

[[noreturn]] void
error_loop()
{
  Serial.println("ERROR: I entered the error loop");
  while (true) {
    digitalWrite(LED_BUILTIN,
                 HIGH); // turn the LED on (HIGH is the voltage level)
    delay(1000);        // wait for a second
    digitalWrite(LED_BUILTIN,
                 LOW); // turn the LED off by making the voltage LOW
    delay(1000);       // wait for a second
  }
}
