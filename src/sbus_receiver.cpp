#include "sbus_receiver.h"

void SBUSReceiver::init() {
  // Configure RXD0 (GPIO3) for SBUS
  // Default Arduino Serial uses RXD0, so we use Serial
  Serial.begin(SBUS_BAUDRATE, SERIAL_8E2);
  Serial.println("[SBUS] Initialized at 100000 baud, 8E2");
  
  // Initialize all channels to neutral
  for (int i = 0; i < 16; i++) {
    channels[i] = 1500;
  }
}

void SBUSReceiver::update() {
  // Read available bytes from SBUS serial
  while (Serial.available()) {
    uint8_t byte = Serial.read();
    
    // SBUS frame starts with 0x0F
    if (buffer_index == 0 && byte != 0x0F) {
      continue;
    }
    
    rx_buffer[buffer_index++] = byte;
    
    // Complete frame received
    if (buffer_index >= SBUS_FRAME_SIZE) {
      buffer_index = 0;
      
      // Parse the frame
      if (parseFrame()) {
        last_update = millis();
        failsafe = false;
        frame_lost = false;
      } else {
        // Reset on bad frame
        buffer_index = 0;
      }
    }
  }
  
  // Check for signal loss (no update in 100ms)
  if (millis() - last_update > 100) {
    failsafe = true;
    frame_lost = true;
    // Set throttle to minimum on failsafe
    channels[2] = 1000;
  }
}

bool SBUSReceiver::parseFrame() {
  // Verify frame boundaries
  if (rx_buffer[0] != 0x0F || rx_buffer[24] != 0x00) {
    return false;
  }
  
  // Verify end byte
  if ((rx_buffer[23] & 0x0F) != 0x00) {
    return false;
  }
  
  // Check failsafe bit (bit 3 of byte 23)
  if (rx_buffer[23] & 0x08) {
    failsafe = true;
  }
  
  // Check frame lost bit (bit 2 of byte 23)
  if (rx_buffer[23] & 0x04) {
    frame_lost = true;
  }
  
  // Decode 16 channels (11 bits each)
  channels[0]  = ((rx_buffer[1]    | rx_buffer[2] << 8)                 & 0x07FF);
  channels[1]  = ((rx_buffer[2]>>3 | rx_buffer[3] << 5)                 & 0x07FF);
  channels[2]  = ((rx_buffer[3]>>6 | rx_buffer[4] << 2 | rx_buffer[5]<<10) & 0x07FF);
  channels[3]  = ((rx_buffer[5]>>1 | rx_buffer[6] << 7)                 & 0x07FF);
  channels[4]  = ((rx_buffer[6]>>4 | rx_buffer[7] << 4)                 & 0x07FF);
  channels[5]  = ((rx_buffer[7]>>7 | rx_buffer[8] << 1 | rx_buffer[9]<<9) & 0x07FF);
  channels[6]  = ((rx_buffer[9]>>2 | rx_buffer[10] << 6)                & 0x07FF);
  channels[7]  = ((rx_buffer[10]>>5| rx_buffer[11] << 3)                & 0x07FF);
  channels[8]  = ((rx_buffer[12]   | rx_buffer[13] << 8)                & 0x07FF);
  channels[9]  = ((rx_buffer[13]>>3| rx_buffer[14] << 5)                & 0x07FF);
  channels[10] = ((rx_buffer[14]>>6| rx_buffer[15] << 2 | rx_buffer[16]<<10) & 0x07FF);
  channels[11] = ((rx_buffer[16]>>1| rx_buffer[17] << 7)                & 0x07FF);
  channels[12] = ((rx_buffer[17]>>4| rx_buffer[18] << 4)                & 0x07FF);
  channels[13] = ((rx_buffer[18]>>7| rx_buffer[19] << 1 | rx_buffer[20]<<9) & 0x07FF);
  channels[14] = ((rx_buffer[20]>>2| rx_buffer[21] << 6)                & 0x07FF);
  channels[15] = ((rx_buffer[21]>>5| rx_buffer[22] << 3)                & 0x07FF);
  
  // Convert from 11-bit (0-2047) to PWM range (1000-2000)
  for (int i = 0; i < 16; i++) {
    channels[i] = (channels[i] * 1000) / 2047 + 1000;
  }
  
  return true;
}

uint16_t SBUSReceiver::getChannel(uint8_t ch) {
  if (ch >= 16) return 1500;
  return channels[ch];
}
