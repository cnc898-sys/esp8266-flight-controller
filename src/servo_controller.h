#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <Arduino.h>

class ServoController {
public:
  void init();
  void writeMicroseconds(uint8_t channel, uint16_t value);
  
private:
  // PWM pin assignments
  static const uint8_t CH1_PIN = 12;  // GPIO12 (D6) - Aileron
  static const uint8_t CH2_PIN = 13;  // GPIO13 (D7) - Elevator
  static const uint8_t CH3_PIN = 16;  // GPIO16 (D0) - Throttle
  static const uint8_t CH4_PIN = 14;  // GPIO14 (D5) - Rudder
  
  static const uint16_t PWM_FREQ = 50;  // 50Hz standard servo frequency
  static const uint16_t PWM_RANGE = 1023;  // ESP8266 PWM resolution
};

#endif
