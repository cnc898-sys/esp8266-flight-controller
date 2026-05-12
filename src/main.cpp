#include <Arduino.h>
#include "sbus_receiver.h"
#include "imu_handler.h"
#include "servo_controller.h"
#include "flight_controller.h"

// Global objects
SBUSReceiver sbus;
IMUHandler imu;
ServoController servo;
FlightController fc;

// Timing variables
unsigned long last_imu_time = 0;
unsigned long last_fc_time = 0;
const unsigned long IMU_INTERVAL = 5000;   // 200Hz = 5ms
const unsigned long FC_INTERVAL = 20000;   // 50Hz = 20ms

void setup() {
  Serial.begin(115200);
  delay(100);
  
  Serial.println("\n\n=== ESP8266 Flight Controller Initializing ===");
  
  // Initialize servo controller
  Serial.println("[INIT] Initializing Servo Controller...");
  servo.init();
  servo.writeMicroseconds(1, 1500);
  servo.writeMicroseconds(2, 1500);
  servo.writeMicroseconds(3, 1000);
  servo.writeMicroseconds(4, 1500);
  delay(500);
  
  // Initialize IMU
  Serial.println("[INIT] Initializing IMU (MPU6050)...");
  if (!imu.init()) {
    Serial.println("[ERROR] IMU initialization failed!");
    while (1) {
      delay(1000);
      Serial.println("[ERROR] IMU not responding...");
    }
  }
  delay(500);
  
  // Initialize SBUS receiver
  Serial.println("[INIT] Initializing SBUS Receiver...");
  sbus.init();
  delay(500);
  
  // Initialize flight controller
  Serial.println("[INIT] Initializing Flight Controller...");
  fc.init();
  delay(500);
  
  Serial.println("[INIT] Calibrating gyro (keep aircraft level for 3 seconds)...");
  delay(3000);
  imu.calibrateGyro();
  
  Serial.println("[READY] Flight Controller Ready!");
  Serial.println("=== System Online ===");
  delay(500);
  
  last_imu_time = micros();
  last_fc_time = micros();
}

void loop() {
  unsigned long now = micros();
  
  // Update SBUS (always, as fast as possible)
  sbus.update();
  
  // IMU update at 200Hz
  if (now - last_imu_time >= IMU_INTERVAL) {
    last_imu_time = now;
    imu.update();
  }
  
  // Flight control at 50Hz
  if (now - last_fc_time >= FC_INTERVAL) {
    last_fc_time = now;
    
    // Get RC input
    uint16_t ch1 = sbus.getChannel(0);  // Aileron
    uint16_t ch2 = sbus.getChannel(1);  // Elevator
    uint16_t ch3 = sbus.getChannel(2);  // Throttle
    uint16_t ch4 = sbus.getChannel(3);  // Rudder
    uint16_t ch5 = sbus.getChannel(4);  // Mode switch
    
    // Get IMU data
    float roll = imu.getRoll();
    float pitch = imu.getPitch();
    float yaw = imu.getYaw();
    
    // Determine flight mode
    bool stabilize_mode = (ch5 >= 1500);
    
    if (stabilize_mode) {
      // Stabilize mode: use PID control
      float roll_target = (ch1 - 1500.0) * 0.03;  // ±45° range
      float pitch_target = (ch2 - 1500.0) * 0.03; // ±45° range
      
      // Clamp targets
      roll_target = constrain(roll_target, -45.0, 45.0);
      pitch_target = constrain(pitch_target, -45.0, 45.0);
      
      // Run PID controllers
      int16_t aileron_out = fc.updateRollPID(roll, roll_target);
      int16_t elevator_out = fc.updatePitchPID(pitch, pitch_target);
      
      // Write servo outputs (with RC input mixed for direct control)
      servo.writeMicroseconds(1, 1500 + aileron_out);   // CH1: Aileron
      servo.writeMicroseconds(2, 1500 + elevator_out);  // CH2: Elevator
      servo.writeMicroseconds(3, ch3);                   // CH3: Throttle (pass-through)
      servo.writeMicroseconds(4, ch4);                   // CH4: Rudder (pass-through)
      
    } else {
      // Manual mode: direct passthrough
      servo.writeMicroseconds(1, ch1);
      servo.writeMicroseconds(2, ch2);
      servo.writeMicroseconds(3, ch3);
      servo.writeMicroseconds(4, ch4);
    }
    
    // Debug output (every 200ms)
    static unsigned long last_debug = 0;
    if (now - last_debug > 200000) {
      last_debug = now;
      
      Serial.print("[IMU] Roll: ");
      Serial.print(roll, 1);
      Serial.print("° Pitch: ");
      Serial.print(pitch, 1);
      Serial.print("° Yaw: ");
      Serial.print(yaw, 1);
      Serial.println("°");
      
      Serial.print("[RC] CH1:");
      Serial.print(ch1);
      Serial.print(" CH2:");
      Serial.print(ch2);
      Serial.print(" CH3:");
      Serial.print(ch3);
      Serial.print(" CH4:");
      Serial.print(ch4);
      Serial.print(" CH5:");
      Serial.print(ch5);
      Serial.print(" Mode:");
      Serial.println(stabilize_mode ? "STABILIZE" : "MANUAL");
      
      if (sbus.failsafe) {
        Serial.println("[WARN] SBUS FAILSAFE ACTIVE!");
      }
    }
  }
}
