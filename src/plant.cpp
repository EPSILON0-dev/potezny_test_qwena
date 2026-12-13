#include <Arduino.h>
#include <SoftwareSerial.h>
#include "modbus.h"

// ---- FOPDT process: G(s) = K * e^(-L*s) / (tau*s + 1) ----
// Randomly chosen parameters:
static const float K   = 1.5f;   // process gain
static const float TAU = 2.0f;   // time constant [s]
static const float L   = 1.0f;   // dead time [s]
static const float TS  = 0.1f;   // plant sample time [s] -> 10 Hz

SoftwareSerial mbSerial(D6, D5, false);  // RX, TX (same wires as ping-pong test)

int16_t regs[8];
float y = 0.0f;
float uBuf[64];      // delay line for dead time
int uIdx = 0;
int delaySteps = 0;

void processFrame(uint8_t *req, int len) {
  if (len < 8 || req[0] != MB_SLAVE_ID) return;
  uint16_t crc = mb_crc16(req, len - 2);
  if (req[len - 2] != (crc & 0xFF) || req[len - 1] != (crc >> 8)) return;

  uint8_t func = req[1];
  uint16_t addr = (req[2] << 8) | req[3];

  if (func == 0x03) {                 // read holding registers
    uint16_t qty = (req[4] << 8) | req[5];
    if (addr + qty > 8 || qty > 4) return;
    uint8_t resp[3 + 2 * 4];
    resp[0] = MB_SLAVE_ID;
    resp[1] = 0x03;
    resp[2] = 2 * qty;
    for (int i = 0; i < qty; i++) {
      resp[3 + 2 * i] = regs[addr + i] >> 8;
      resp[4 + 2 * i] = regs[addr + i] & 0xFF;
    }
    uint16_t c = mb_crc16(resp, 3 + 2 * qty);
    resp[3 + 2 * qty]     = c & 0xFF;
    resp[4 + 2 * qty]     = c >> 8;
    mbSerial.write(resp, 5 + 2 * qty);
  } else if (func == 0x06) {          // write single register
    if (addr >= 8) return;
    int16_t val = (req[4] << 8) | req[5];
    regs[addr] = val;
    uint8_t resp[8] = {MB_SLAVE_ID, 0x06, req[2], req[3], req[4], req[5], 0, 0};
    uint16_t c = mb_crc16(resp, 6);
    resp[6] = c & 0xFF;
    resp[7] = c >> 8;
    mbSerial.write(resp, 8);
  }
}

void plantStep() {
  float a = expf(-TS / TAU);
  float b = K * (1.0f - a);
  float u = regs[1] / 100.0f;
  uBuf[uIdx] = u;
  int head = uIdx;
  uIdx = (uIdx + 1) % 64;
  float uDel = uBuf[(head + 64 - delaySteps) % 64];  // u from L seconds ago
  y = a * y + b * uDel;
  int16_t pv100 = (int16_t)lroundf(y * 100.0f);
  if (pv100 > 32767) pv100 = 32767;
  if (pv100 < -32768) pv100 = -32768;
  regs[2] = pv100;
  regs[3] = (int16_t)(millis() / 1000);
}

void setup() {
  Serial.begin(115200);
  mbSerial.begin(MB_BAUD, SWSERIAL_8N1);
  delaySteps = (int)roundf(L / TS);
  for (int i = 0; i < 8; i++) regs[i] = 0;
  y = 0.0f;
  uIdx = 0;
  Serial.println("PLANT ready: FOPDT K=1.5 tau=2.0 L=1.0 @10Hz, Modbus slave ID 9");
}

void loop() {
  // Modbus: requests are fixed 8 bytes
  static uint8_t buf[8];
  static int got = 0;
  static uint32_t lastByte = 0;
  while (mbSerial.available() && got < 8) {
    buf[got++] = mbSerial.read();
    lastByte = millis();
  }
  if (got == 8) {
    processFrame(buf, 8);
    got = 0;
  } else if (got > 0 && (millis() - lastByte) > 20) {
    got = 0;  // stale partial frame, drop it
  }

  // 10 Hz plant tick
  static uint32_t nextTick = 0;
  if ((int32_t)(millis() - nextTick) >= 0) {
    nextTick = millis() + (uint32_t)(TS * 1000);
    plantStep();
  }
}