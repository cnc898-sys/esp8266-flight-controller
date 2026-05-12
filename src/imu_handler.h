#ifndef IMU_HANDLER_H
#define IMU_HANDLER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

class IMUHandler {
public:
  bool init();
  void update();
  void calibrateGyro();
  
  float getRoll() const { return roll; }
  float getPitch() const { return pitch; }
  float getYaw() const { return yaw; }
  
  float getGyroX() const { return gyro_x; }
  float getGyroY() const { return gyro_y; }
  float getGyroZ() const { return gyro_z; }
  
private:
  static const uint8_t SDA_PIN = 4;   // GPIO4 (D2)
  static const uint8_t SCL_PIN = 5;   // GPIO5 (D1)
  static const float SAMPLE_RATE = 200.0; // Hz
  static const float DT = 1.0 / SAMPLE_RATE;
  static const float ALPHA = 0.98;  // Complementary filter weight
  
  Adafruit_MPU6050 mpu;
  sensors_event_t accel, gyro, temp;
  
  // Attitude angles
  float roll = 0;
  float pitch = 0;
  float yaw = 0;
  
  // Raw sensor data
  float accel_x = 0, accel_y = 0, accel_z = 0;
  float gyro_x = 0, gyro_y = 0, gyro_z = 0;
  
  // Calibration offsets
  float gyro_offset_x = 0;
  float gyro_offset_y = 0;
  float gyro_offset_z = 0;
};

#endif
