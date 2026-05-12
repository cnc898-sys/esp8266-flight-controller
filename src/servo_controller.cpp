#include "servo_controller.h"

void ServoController::init() {
  // Initialize PWM pins
  pinMode(CH1_PIN, OUTPUT);
  pinMode(CH2_PIN, OUTPUT);
  pinMode(CH3_PIN, OUTPUT);
  pinMode(CH4_PIN, OUTPUT);
  
  // Set PWM frequency to 50Hz for standard servo
  analogWriteFreq(50);
  
  Serial.println("[SERVO] PWM controller initialized at 50Hz");
  Serial.print("[SERVO] CH1 on GPIO");
  Serial.print(CH1_PIN);
  Serial.print(", CH2 on GPIO");
  Serial.print(CH2_PIN);
  Serial.print(", CH3 on GPIO");
  Serial.print(CH3_PIN);
  Serial.print(", CH4 on GPIO");
  Serial.println(CH4_PIN);
}

void ServoController::writeMicroseconds(uint8_t channel, uint16_t value) {
  // Clamp value to valid servo range (1000-2000 microseconds)
  value = constrain(value, 1000, 2000);
  
  // Convert microseconds to PWM duty cycle
  // At 50Hz: period = 20ms = 20000us
  // duty = (value - 1000) / 20000 * 1023 for range 1000-2000
  // Simplified: duty = (value - 1000) / 19.54
  uint16_t pwm_value = (value - 1000) / 19.54;
  pwm_value = constrain(pwm_value, 0, 1023);
  
  switch (channel) {
    case 1:
      analogWrite(CH1_PIN, pwm_value);
      break;
    case 2:
      analogWrite(CH2_PIN, pwm_value);
      break;
    case 3:
      analogWrite(CH3_PIN, pwm_value);
      break;
    case 4:
      analogWrite(CH4_PIN, pwm_value);
      break;
    default:
      break;
  }
}
