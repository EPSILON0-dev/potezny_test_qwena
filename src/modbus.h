#pragma once
#include <Arduino.h>

#define MB_SLAVE_ID 9
#define MB_BAUD     9600

// Modbus holding-register map (all values x100 fixed point):
//   0: setpoint SP      (written by controller, informational)
//   1: control output U (written by controller)
//   2: process variable PV (plant -> controller)
//   3: plant uptime seconds

inline uint16_t mb_crc16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}