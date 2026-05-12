#ifndef SBUS_RECEIVER_H
#define SBUS_RECEIVER_H

#include <Arduino.h>

class SBUSReceiver {
public:
  volatile bool failsafe = false;
  volatile bool frame_lost = false;
  
  void init();
  void update();
  uint16_t getChannel(uint8_t ch);
  
private:
  static const uint8_t SBUS_FRAME_SIZE = 25;
  static const uint16_t SBUS_BAUDRATE = 100000;
  
  uint8_t rx_buffer[SBUS_FRAME_SIZE];
  uint8_t buffer_index = 0;
  uint16_t channels[16];
  unsigned long last_update = 0;
  
  bool parseFrame();
  static void serialEvent();
};

#endif
