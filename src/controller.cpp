#include <Arduino.h>
#include <SoftwareSerial.h>
#include "modbus.h"

// ---- Controller: Modbus master + interactive console + Ziegler-Nichols auto-tune ----
// PID runs at 2 Hz (500 ms). USB serial (115200) is a command console:
//   HELP                     list commands
//   GET PV                   read process variable
//   GET STATE                full state (gains, sp, pv, u, flags)
//   SET SP <val>             set setpoint
//   SET PID <kp> <ki> <kd>   set PID gains manually
//   START / STOP             start/stop closed-loop control
//   TUNE                     run settle + step-test identification, apply Z-N gains
//   MONITOR ON|OFF           toggle continuous CSV logging
// All command replies start with '>'; CSV log lines do not.

SoftwareSerial mbSerial(D6, D5, false);  // RX, TX

static const float TS_CTRL  = 0.5f;      // 2 Hz regulator
static const float U_MAX    = 3.0f;      // actuator limit
static const float U_STEP   = 1.0f;      // identification step
static const uint32_t SETTLE_MS   = 15000;  // >= 7.5*tau for tau=2s
static const uint32_t IDENTIFY_MS = 10000;

// ---- Modbus master ----
bool mbReadHolding(uint16_t addr, uint16_t qty, int16_t *out) {
  uint8_t req[8] = {MB_SLAVE_ID, 0x03, addr >> 8, addr & 0xFF,
                    qty >> 8, qty & 0xFF, 0, 0};
  uint16_t c = mb_crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  mbSerial.write(req, 8);

  int respLen = 5 + 2 * qty;
  uint8_t resp[16];
  int got = 0;
  uint32_t start = millis();
  while (got < respLen) {
    if (mbSerial.available()) resp[got++] = mbSerial.read();
    else if ((millis() - start) > 300) return false;
  }
  if (resp[0] != MB_SLAVE_ID || resp[1] != 0x03 || resp[2] != 2 * qty) return false;
  uint16_t rc = mb_crc16(resp, respLen - 2);
  if (resp[respLen - 2] != (rc & 0xFF) || resp[respLen - 1] != (rc >> 8)) return false;
  for (int i = 0; i < qty; i++) out[i] = (resp[3 + 2 * i] << 8) | resp[4 + 2 * i];
  return true;
}

bool mbWriteSingle(uint16_t addr, int16_t val) {
  uint8_t req[8] = {MB_SLAVE_ID, 0x06, addr >> 8, addr & 0xFF,
                    val >> 8, val & 0xFF, 0, 0};
  uint16_t c = mb_crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  mbSerial.write(req, 8);

  uint8_t resp[8];
  int got = 0;
  uint32_t start = millis();
  while (got < 8) {
    if (mbSerial.available()) resp[got++] = mbSerial.read();
    else if ((millis() - start) > 300) return false;
  }
  uint16_t rc = mb_crc16(resp, 6);
  return resp[0] == MB_SLAVE_ID && resp[1] == 0x06 &&
         resp[6] == (rc & 0xFF) && resp[7] == (rc >> 8);
}

// ---- Control state ----
enum TuneState { T_IDLE = 0, T_SETTLE = 1, T_IDENTIFY = 2 };
TuneState tuneState = T_IDLE;
bool running = false;
bool monitorOn = false;

float Kp = 0, Ki = 0, Kd = 0;
float integ = 0, pvPrev = 0, u = 0, sp = 0, pv = 0;

// identification data
float pvTrace[64];
int pvN = 0;
float pv0 = 0;
uint32_t settleStart = 0, identStart = 0;
uint32_t t0;

void tunePid() {
  float span = pvTrace[pvN - 1] - pv0;
  float Kest = span / U_STEP;

  float Lest = 0;
  for (int i = 0; i < pvN; i++) {
    if (pvTrace[i] > pv0 + 0.02f * span) { Lest = i * TS_CTRL; break; }
  }
  float target = pv0 + 0.632f * span;
  float t63 = 0;
  for (int i = 0; i < pvN; i++) {
    if (pvTrace[i] >= target) { t63 = i * TS_CTRL; break; }
  }
  float tauest = t63 - Lest;

  if (Kest < 0.2f)   Kest = 0.2f;
  if (Lest < 0.25f)  Lest = 0.25f;
  if (tauest < 0.3f) tauest = 0.3f;

  // Ziegler-Nichols classic PID (process reaction curve)
  Kp = 1.2f * tauest / (Kest * Lest);
  float Ti = 2.0f * Lest;
  float Td = 0.5f * Lest;
  Ki = Kp / Ti;
  Kd = Kp * Td;

  Serial.printf(">TUNED: Kest=%.2f tauest=%.2f Lest=%.2f -> Kp=%.3f Ki=%.3f Kd=%.3f\n",
                Kest, tauest, Lest, Kp, Ki, Kd);
}

void handleTuning() {
  if (tuneState == T_SETTLE) {
    u = 0;
    mbWriteSingle(1, 0);
    if ((millis() - settleStart) >= SETTLE_MS) {
      pv0 = pv;
      u = U_STEP;
      mbWriteSingle(1, (int16_t)(U_STEP * 100));
      pvN = 0;
      identStart = millis();
      tuneState = T_IDENTIFY;
    }
  } else if (tuneState == T_IDENTIFY) {
    if (pvN < 64) pvTrace[pvN++] = pv;
    if ((millis() - identStart) >= IDENTIFY_MS) {
      tunePid();
      running = true;
      integ = 0;
      pvPrev = pv;
      tuneState = T_IDLE;
    }
  }
}

// ---- Console ----
char lineBuf[80];
int lineLen = 0;

void processCommand(char *line) {
  // tokenize on spaces
  char *tok = strtok(line, " ");
  if (!tok) return;

  if (!strcasecmp(tok, "HELP")) {
    Serial.println(F(">HELP: GET PV | GET STATE | SET SP <v> | SET PID <kp> <ki> <kd> | START | STOP | TUNE | MONITOR ON|OFF"));
  } else if (!strcasecmp(tok, "GET")) {
    char *sub = strtok(NULL, " ");
    if (sub && !strcasecmp(sub, "PV")) {
      Serial.printf(">PV %.3f\n", pv);
    } else if (sub && !strcasecmp(sub, "STATE")) {
      Serial.printf(">STATE run=%d tune=%d sp=%.2f pv=%.3f u=%.3f Kp=%.3f Ki=%.3f Kd=%.3f\n",
                    (int)running, (int)tuneState, sp, pv, u, Kp, Ki, Kd);
    } else {
      Serial.println(F(">ERR: GET expects PV or STATE"));
    }
  } else if (!strcasecmp(tok, "SET")) {
    char *sub = strtok(NULL, " ");
    if (sub && !strcasecmp(sub, "SP")) {
      char *v = strtok(NULL, " ");
      float val = v ? atof(v) : 0;
      if (val > 10) val = 10;
      if (val < -10) val = -10;
      sp = val;
      mbWriteSingle(0, (int16_t)(sp * 100));  // informational
      Serial.printf(">OK SP=%.2f\n", sp);
    } else if (sub && !strcasecmp(sub, "PID")) {
      char *a = strtok(NULL, " "), *b = strtok(NULL, " "), *c = strtok(NULL, " ");
      if (!a || !b || !c) {
        Serial.println(F(">ERR: SET PID needs kp ki kd"));
        return;
      }
      Kp = atof(a); Ki = atof(b); Kd = atof(c);
      if (Kp < 0) Kp = 0; if (Ki < 0) Ki = 0; if (Kd < 0) Kd = 0;
      if (Kp > 100) Kp = 100; if (Ki > 100) Ki = 100; if (Kd > 100) Kd = 100;
      Serial.printf(">OK PID=%.3f,%.3f,%.3f\n", Kp, Ki, Kd);
    } else {
      Serial.println(F(">ERR: SET expects SP or PID"));
    }
  } else if (!strcasecmp(tok, "START")) {
    if (tuneState != T_IDLE) {
      Serial.println(F(">ERR: tune in progress"));
    } else {
      running = true;
      integ = 0;
      pvPrev = pv;
      Serial.println(F(">OK RUNNING"));
    }
  } else if (!strcasecmp(tok, "STOP")) {
    running = false;
    u = 0;
    mbWriteSingle(1, 0);
    Serial.println(F(">OK STOPPED"));
  } else if (!strcasecmp(tok, "TUNE")) {
    if (tuneState != T_IDLE) {
      Serial.println(F(">ERR: tune already in progress"));
    } else {
      settleStart = millis();
      tuneState = T_SETTLE;
      Serial.println(F(">TUNE: settling 15s, then step-test 10s, then Z-N gains applied"));
    }
  } else if (!strcasecmp(tok, "MONITOR")) {
    char *sub = strtok(NULL, " ");
    if (sub && !strcasecmp(sub, "ON"))       { monitorOn = true;  Serial.println(F(">OK MONITOR ON")); }
    else if (sub && !strcasecmp(sub, "OFF")) { monitorOn = false; Serial.println(F(">OK MONITOR OFF")); }
    else Serial.println(F(">ERR: MONITOR expects ON or OFF"));
  } else {
    Serial.println(F(">ERR: unknown command (try HELP)"));
  }
}

void setup() {
  Serial.begin(115200);
  mbSerial.begin(MB_BAUD, SWSERIAL_8N1);
  delay(100);
  t0 = millis();
  // fail-safe: drive plant output to 0 at boot
  mbWriteSingle(1, 0);
  mbWriteSingle(0, 0);
  Serial.println(F(">READY console ready: send HELP"));
}

void loop() {
  // 1) console input
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = 0;
        processCommand(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < (int)sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = toupper((unsigned char)c);
    }
  }

  // 2) 2 Hz control tick
  static uint32_t nextTick = 0;
  if ((int32_t)(millis() - nextTick) < 0) return;
  nextTick = millis() + (uint32_t)(TS_CTRL * 1000);

  uint32_t t = millis() - t0;

  int16_t pv100 = 0;
  bool ok = mbReadHolding(2, 1, &pv100);
  if (ok) pv = pv100 / 100.0f;

  handleTuning();

  // PID (only when running and not tuning)
  if (running && tuneState == T_IDLE) {
    float e = sp - pv;
    float dPv = (pv - pvPrev) / TS_CTRL;   // derivative on measurement
    pvPrev = pv;
    integ += e * TS_CTRL;

    float uNew = Kp * e + Ki * integ - Kd * dPv;
    if (uNew > U_MAX)  { uNew = U_MAX;  if (e > 0) integ -= e * TS_CTRL; }
    if (uNew < -U_MAX) { uNew = -U_MAX; if (e < 0) integ -= e * TS_CTRL; }
    u = uNew;
    mbWriteSingle(1, (int16_t)(u * 100));
  }

  // 3) CSV monitor
  if (monitorOn) {
    Serial.printf("%lu,%d,%d,%.2f,%.3f,%.3f\n",
                  (unsigned long)t, (int)running, (int)tuneState, sp, pv, u);
  }
}