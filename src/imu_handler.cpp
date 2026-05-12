#include "imu_handler.h"

bool IMUHandler::init() {
  // Initialize software I2C on GPIO4 (SDA) and GPIO5 (SCL)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  
  // Initialize MPU6050
  if (!mpu.begin(0x68)) {
    Serial.println("[IMU] MPU6050 not found at address 0x68");
    return false;
  }
  
  // Configure accelerometer
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
  
  Serial.println("[IMU] MPU6050 initialized successfully");
  delay(100);
  
  return true;
}

void IMUHandler::calibrateGyro() {
  Serial.println("[IMU] Calibrating gyroscope...");
  
  float sum_x = 0, sum_y = 0, sum_z = 0;
  const int samples = 1000; // 200Hz * 5 seconds
  
  for (int i = 0; i < samples; i++) {
    mpu.getEvent(&accel, &gyro, &temp);
    sum_x += gyro.gyro.x;
    sum_y += gyro.gyro.y;
    sum_z += gyro.gyro.z;
    delay(5); // 200Hz
  }
  
  gyro_offset_x = sum_x / samples;
  gyro_offset_y = sum_y / samples;
  gyro_offset_z = sum_z / samples;
  
  Serial.print("[IMU] Gyro offsets - X: ");
  Serial.print(gyro_offset_x, 4);
  Serial.print(" Y: ");
  Serial.print(gyro_offset_y, 4);
  Serial.print(" Z: ");
  Serial.println(gyro_offset_z, 4);
}

void IMUHandler::update() {
  // Read accelerometer and gyroscope
  mpu.getEvent(&accel, &gyro, &temp);
  
  accel_x = accel.acceleration.x;
  accel_y = accel.acceleration.y;
  accel_z = accel.acceleration.z;
  
  // Apply gyro calibration offsets
  gyro_x = gyro.gyro.x - gyro_offset_x;
  gyro_y = gyro.gyro.y - gyro_offset_y;
  gyro_z = gyro.gyro.z - gyro_offset_z;
  
  // Calculate accelerometer angles
  float accel_roll = atan2(accel_y, accel_z) * 57.29578;   // rad to deg
  float accel_pitch = atan2(-accel_x, sqrt(accel_y*accel_y + accel_z*accel_z)) * 57.29578;
  
  // Complementary filter
  // High weight (ALPHA) to gyro for fast response, low weight to accel for drift correction
  roll = ALPHA * (roll + gyro_x * DT) + (1.0 - ALPHA) * accel_roll;
  pitch = ALPHA * (pitch + gyro_y * DT) + (1.0 - ALPHA) * accel_pitch;
  yaw = yaw + gyro_z * DT;  // Yaw from gyro only (accel can't measure)
  
  // Constrain angles
  if (roll > 180) roll -= 360;
  if (roll < -180) roll += 360;
  
  if (pitch > 180) pitch -= 360;
  if (pitch < -180) pitch += 360;
  
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
}
