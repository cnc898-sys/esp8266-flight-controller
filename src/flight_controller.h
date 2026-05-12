#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <Arduino.h>

struct PIDController {
  float Kp = 4.5;
  float Ki = 0.1;
  float Kd = 2.0;
  
  float integral = 0;
  float last_error = 0;
  float output = 0;
  
  static const float MAX_INTEGRAL = 50.0;  // Anti-windup
  static const float MAX_OUTPUT = 500.0;   // ±500us output
};

class FlightController {
public:
  void init();
  int16_t updateRollPID(float roll, float target_roll);
  int16_t updatePitchPID(float pitch, float target_pitch);
  
private:
  PIDController roll_pid;
  PIDController pitch_pid;
  
  static const float DT = 0.02;  // 50Hz = 20ms
  
  int16_t updatePID(PIDController& pid, float current, float target);
};

#endif
