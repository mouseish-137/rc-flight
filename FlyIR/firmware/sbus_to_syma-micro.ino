// RadioMaster R81 (SBUS on Serial1 / Pin 0) -> Syma S107G IR Relay (Pin 9)
// Board: Arduino Micro (ATmega32U4, 5V / 16 MHz)

#include <Arduino.h>

// --- Configuration ---
const uint8_t IR_PIN = 9;          // Timer1 OC1A (do not change without updating timer registers)
const bool CHANNEL_B = false;      // false = Channel A (120ms), true = Channel B (180ms)
const bool DEBUG_SERIAL = false;   // Set true to print mapped values over USB Serial Monitor

// Flip any of these to true if a stick moves backward on the S107G
const bool INVERT_THROTTLE = false;
const bool INVERT_YAW      = false;
const bool INVERT_PITCH    = false;
const bool INVERT_TRIM     = false;

// Typical SBUS endpoints
const uint16_t SBUS_MIN = 172;
const uint16_t SBUS_MAX = 1811;

// --- State ---
uint8_t sbusBuf[25];
uint8_t sbusIdx = 0;

uint8_t yawVal      = 63;
uint8_t pitchVal    = 63;
uint8_t throttleVal = 0;
uint8_t trimVal     = 63;

unsigned long lastTxMs = 0;
unsigned long lastSbusMs = 0;
const unsigned long TX_INTERVAL_MS = CHANNEL_B ? 180 : 120;
const unsigned long FAILSAFE_TIMEOUT_MS = 500;

// --- Hardware 38 kHz Carrier (Timer1 CTC on Pin 9 / OC1A) ---
void setupCarrierTimer() {
  pinMode(IR_PIN, OUTPUT);
  digitalWrite(IR_PIN, LOW);

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;

  // 16 MHz / (2 * (209 + 1)) = 38,095 Hz
  OCR1A  = 209;
  TCCR1B = _BV(WGM12) | _BV(CS10); // CTC mode, prescaler = 1
}

inline void carrierOn() {
  TCNT1 = 0;
  TCCR1A |= _BV(COM1A0); // Toggle OC1A (Pin 9) on compare match
}

inline void carrierOff() {
  TCCR1A &= ~_BV(COM1A0); // Disconnect OC1A
  digitalWrite(IR_PIN, LOW);
}

void sendSymaPacket(uint8_t yaw, uint8_t pitch, uint8_t throttle, uint8_t trim, bool chanB) {
  uint8_t thrByte = (throttle & 0x7F) | (chanB ? 0x80 : 0x00);
  uint8_t packet[4] = {
    (uint8_t)(yaw & 0x7F),
    (uint8_t)(pitch & 0x7F),
    thrByte,
    (uint8_t)(trim & 0x7F)
  };

  // Header: 2000 us mark, 2000 us space
  carrierOn();
  delayMicroseconds(2000);
  carrierOff();
  delayMicroseconds(2000);

  // 32 bits, MSB first: 300 us mark + 300 us (0) or 600 us (1) space
  for (uint8_t i = 0; i < 4; i++) {
    for (int8_t bit = 7; bit >= 0; bit--) {
      carrierOn();
      delayMicroseconds(300);
      carrierOff();
      if ((packet[i] >> bit) & 0x01) {
        delayMicroseconds(600);
      } else {
        delayMicroseconds(300);
      }
    }
  }

  // Stop mark: 300 us
  carrierOn();
  delayMicroseconds(300);
  carrierOff();
}

uint8_t mapSbus(uint16_t val, bool invert) {
  if (val < SBUS_MIN) val = SBUS_MIN;
  if (val > SBUS_MAX) val = SBUS_MAX;
  uint8_t out = (uint8_t)(((uint32_t)(val - SBUS_MIN) * 127UL) / (SBUS_MAX - SBUS_MIN));
  return invert ? (127 - out) : out;
}

void parseSbusFrame(const uint8_t *f) {
  uint16_t ch[5];
  ch[0] = ((f[1]      | (f[2] << 8)) & 0x07FF);                   // CH1: Roll (unused)
  ch[1] = (((f[2] >> 3) | (f[3] << 5)) & 0x07FF);                 // CH2: Pitch
  ch[2] = (((f[3] >> 6) | (f[4] << 2) | (f[5] << 10)) & 0x07FF);  // CH3: Throttle
  ch[3] = (((f[5] >> 1) | (f[6] << 7)) & 0x07FF);                 // CH4: Yaw
  ch[4] = (((f[6] >> 4) | (f[7] << 4)) & 0x07FF);                 // CH5: Yaw Trim (optional)

  bool failsafe = (f[23] & 0x08) != 0;
  lastSbusMs = millis();

  if (failsafe) {
    throttleVal = 0;
    return;
  }

  pitchVal    = mapSbus(ch[1], INVERT_PITCH);
  throttleVal = mapSbus(ch[2], INVERT_THROTTLE);
  yawVal      = mapSbus(ch[3], INVERT_YAW);
  trimVal     = (ch[4] > 0) ? mapSbus(ch[4], INVERT_TRIM) : 63;
}

void readSbus() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (sbusIdx == 0 && b != 0x0F) {
      continue; // Wait for SBUS start byte
    }
    sbusBuf[sbusIdx++] = b;
    if (sbusIdx == 25) {
      if (sbusBuf[24] == 0x00) {
        parseSbusFrame(sbusBuf);
      }
      sbusIdx = 0;
    }
  }
}

void setup() {
  setupCarrierTimer();
  Serial1.begin(100000, SERIAL_8E2);

  if (DEBUG_SERIAL) {
    Serial.begin(115200);
  }
}

void loop() {
  readSbus();

  // Cut throttle if SBUS frames stop arriving
  if (millis() - lastSbusMs > FAILSAFE_TIMEOUT_MS) {
    throttleVal = 0;
  }

  unsigned long now = millis();
  if (now - lastTxMs >= TX_INTERVAL_MS) {
    lastTxMs = now;
    sendSymaPacket(yawVal, pitchVal, throttleVal, trimVal, CHANNEL_B);

    if (DEBUG_SERIAL && Serial) {
      Serial.print("THR:"); Serial.print(throttleVal);
      Serial.print(" YAW:"); Serial.print(yawVal);
      Serial.print(" PIT:"); Serial.print(pitchVal);
      Serial.print(" TRM:"); Serial.println(trimVal);
    }
  }
}
