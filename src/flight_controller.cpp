#include "flight_controller.h"

void FlightController::init() {
  // Initialize PID parameters for roll control
  roll_pid.Kp = 4.5;
  roll_pid.Ki = 0.1;
  roll_pid.Kd = 2.0;
  roll_pid.integral = 0;
  roll_pid.last_error = 0;
  
  // Initialize PID parameters for pitch control
  pitch_pid.Kp = 4.5;
  pitch_pid.Ki = 0.1;
  pitch_pid.Kd = 2.0;
  pitch_pid.integral = 0;
  pitch_pid.last_error = 0;
  
  Serial.println("[FC] Flight Controller initialized");
  Serial.print("[FC] Roll PID: Kp=");
  Serial.print(roll_pid.Kp);
  Serial.print(" Ki=");
  Serial.print(roll_pid.Ki);
  Serial.print(" Kd=");
  Serial.println(roll_pid.Kd);
}

int16_t FlightController::updateRollPID(float roll, float target_roll) {
  return updatePID(roll_pid, roll, target_roll);
}

int16_t FlightController::updatePitchPID(float pitch, float target_pitch) {
  return updatePID(pitch_pid, pitch, target_pitch);
}

int16_t FlightController::updatePID(PIDController& pid, float current, float target) {
  // Calculate error
  float error = target - current;
  
  // Proportional term
  float p_term = pid.Kp * error;
  
  // Integral term (with anti-windup)
  pid.integral += error * DT;
  pid.integral = constrain(pid.integral, -pid.MAX_INTEGRAL, pid.MAX_INTEGRAL);
  float i_term = pid.Ki * pid.integral;
  
  // Derivative term
  float d_term = pid.Kd * (error - pid.last_error) / DT;
  pid.last_error = error;
  
  // Sum PID output
  float output = p_term + i_term + d_term;
  output = constrain(output, -pid.MAX_OUTPUT, pid.MAX_OUTPUT);
  
  return (int16_t)output;
}
