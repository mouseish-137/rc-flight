// ============================================================================
// SBUS (ELRS / S-FHSS) to Syma S107G 38 kHz IR Relay — Carrier & Cadence Fix
// Target: Arduino Micro (ATmega32U4) | Mode 2 (AETR) | Direct CR8 -> Pin 0
//
// Carrier & Encoding Fixes:
//   - Timer1 Fast PWM (Mode 14): 38.005 kHz at 33% duty cycle (prevents AGC
//     saturation and bit-slip on full-throttle 0x7F bursts)
//   - Removed noInterrupts() around the ~33 ms packet so millis() stays
//     accurate and wall-clock cadence stays locked at 120 ms (Ch A) / 180 ms (Ch B)
//   - Retains 2.5 ms SBUS idle-gap sync, 100..1950 sanity check, 4-frame /
//     500 ms debounced failsafe, and 1:1 direct throttle tracking
//   - Non-blocking, rate-limited (~2 Hz) USB serial debug output
// ============================================================================

#include <Arduino.h>

// -------------------- USER CONFIGURATION --------------------
#define DEBUG_SERIAL        true   // Safe to leave true for bench/flight QA; set false to disable USB CDC
#define CHANNEL_B           false  // false = Syma Channel A (120 ms), true = Channel B (180 ms)

#define INVERT_YAW          false
#define INVERT_PITCH        false

const int SBUS_MIN          = 172;
const int SBUS_MAX          = 1811;
const uint16_t SBUS_SANITY_MIN = 100;
const uint16_t SBUS_SANITY_MAX = 1950;

const uint8_t THR_DEADBAND           = 6;    // ~5% of 127; values <= 6 force hard 0
const unsigned long IR_MUTE_DELAY_MS = 400;  // ~3-4 stop packets, then mute IR
const uint8_t FAILSAFE_CONSECUTIVE   = 4;
const unsigned long FAILSAFE_TIMEOUT_MS = 500;

const uint8_t IR_PIN        = 9;             // OC1A (PB5)
const unsigned long PACKET_INTERVAL_MS = CHANNEL_B ? 180 : 120; // True wall-clock period
// ------------------------------------------------------------

// SBUS parser state
uint8_t sbusBuf[25];
uint8_t sbusIdx              = 0;
bool    sbusSynced           = false;
unsigned long lastSbusByteUs = 0;

// Live control values (7-bit: 0..127)
uint8_t outThr  = 0;
uint8_t outYaw  = 63;
uint8_t outPit  = 63;
uint8_t outTrim = 63;

unsigned long lastValidSbusMs = 0;
unsigned long lastPacketMs    = 0;
unsigned long zeroThrStartMs  = 0;
bool    inFailsafe    = true;
uint8_t failsafeCount = 0;
bool    irMuted       = true;

// -------------------- 38 kHz / 33% DUTY HARDWARE CARRIER (TIMER1) --------------------
void setupCarrier38kHz() {
  pinMode(IR_PIN, OUTPUT);
  digitalWrite(IR_PIN, LOW);

  // Timer1 Mode 14 (Fast PWM, TOP = ICR1), prescaler = 1 (16 MHz)
  // f = 16,000,000 / (420 + 1) = 38.005 kHz | OCR1A = 140 -> 33.3% duty cycle
  TCCR1A = (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);
  ICR1   = 420;
  OCR1A  = 140;
  TCNT1  = 0;
}

inline void carrierOn() {
  TCNT1  = 0;
  TCCR1A = (1 << COM1A1) | (1 << WGM11); // Enable non-inverting PWM on OC1A (Pin 9)
}

inline void carrierOff() {
  TCCR1A = (1 << WGM11);                 // Disconnect OC1A
  PORTB &= ~(1 << PB5);                  // Force Pin 9 (PB5) LOW immediately
}

// -------------------- SYMA S107G IR TRANSMITTER --------------------
void sendSymaByte(uint8_t b) {
  for (int8_t i = 7; i >= 0; i--) {
    carrierOn();
    delayMicroseconds(320);
    carrierOff();
    if (b & (1 << i)) {
      delayMicroseconds(660); // Bit '1'
    } else {
      delayMicroseconds(300); // Bit '0'
    }
  }
}

void sendSymaPacket(uint8_t yaw, uint8_t pit, uint8_t thr, uint8_t trim) {
  yaw  &= 0x7F;
  pit  &= 0x7F;
  thr  &= 0x7F;
  trim &= 0x7F;

  if (CHANNEL_B) {
    thr |= 0x80; // Bit 7 selects Channel B
  }

  // Header: 2000 us ON, 2000 us OFF
  carrierOn();
  delayMicroseconds(2000);
  carrierOff();
  delayMicroseconds(2000);

  // 4-byte payload (Yaw, Pitch, Throttle+Channel, Trim)
  sendSymaByte(yaw);
  sendSymaByte(pit);
  sendSymaByte(thr);
  sendSymaByte(trim);

  // Footer pulse: 320 us ON, then OFF
  carrierOn();
  delayMicroseconds(320);
  carrierOff();
}

// -------------------- SBUS DECODER --------------------
void parseSbusFrame(const uint8_t *f) {
  if ((f[23] & 0xF0) != 0) {
    return;
  }

  bool rxFailsafe = (f[23] & 0x08) != 0;
  if (rxFailsafe) {
    if (failsafeCount < FAILSAFE_CONSECUTIVE) {
      failsafeCount++;
    }
    if (failsafeCount >= FAILSAFE_CONSECUTIVE) {
      inFailsafe = true;
      outThr = 0;
      outYaw = 63;
      outPit = 63;
    }
    return;
  }

  uint16_t chPit = (((uint16_t)f[2] >> 3) | ((uint16_t)f[3] << 5)) & 0x07FF;
  uint16_t chThr = (((uint16_t)f[3] >> 6) | ((uint16_t)f[4] << 2) | ((uint16_t)f[5] << 10)) & 0x07FF;
  uint16_t chYaw = (((uint16_t)f[5] >> 1) | ((uint16_t)f[6] << 7)) & 0x07FF;

  if (chPit < SBUS_SANITY_MIN || chPit > SBUS_SANITY_MAX ||
      chThr < SBUS_SANITY_MIN || chThr > SBUS_SANITY_MAX ||
      chYaw < SBUS_SANITY_MIN || chYaw > SBUS_SANITY_MAX) {
    return;
  }

  long rawThr = map((long)chThr, SBUS_MIN, SBUS_MAX, 0, 127);
  long rawYaw = map((long)chYaw, SBUS_MIN, SBUS_MAX, INVERT_YAW ? 127 : 0, INVERT_YAW ? 0 : 127);
  long rawPit = map((long)chPit, SBUS_MIN, SBUS_MAX, INVERT_PITCH ? 127 : 0, INVERT_PITCH ? 0 : 127);

  uint8_t thr = (uint8_t)constrain(rawThr, 0, 127);
  uint8_t yaw = (uint8_t)constrain(rawYaw, 0, 127);
  uint8_t pit = (uint8_t)constrain(rawPit, 0, 127);

  if (thr <= THR_DEADBAND) {
    thr = 0;
  }

  failsafeCount = 0;
  outThr = thr;
  outYaw = yaw;
  outPit = pit;
  inFailsafe = false;
  lastValidSbusMs = millis();
}

void drainSbusBuffer() {
  while (Serial1.available() > 0) {
    unsigned long nowUs = micros();
    uint8_t b = Serial1.read();

    bool afterIdleGap = (nowUs - lastSbusByteUs > 2500);
    lastSbusByteUs = nowUs;

    if (afterIdleGap) {
      sbusSynced = false;
      sbusIdx = 0;
    }

    if (!sbusSynced) {
      if (afterIdleGap && b == 0x0F) {
        sbusBuf[0] = b;
        sbusIdx = 1;
        sbusSynced = true;
      }
    } else {
      sbusBuf[sbusIdx++] = b;
      if (sbusIdx == 25) {
        sbusSynced = false;
        sbusIdx = 0;
        if (sbusBuf[24] == 0x00) {
          parseSbusFrame(sbusBuf);
        }
      }
    }
  }
}

// -------------------- MAIN SETUP & LOOP --------------------
void setup() {
  setupCarrier38kHz();
  carrierOff();
  Serial1.begin(100000, SERIAL_8E2);
  lastSbusByteUs = micros();

#if DEBUG_SERIAL
  Serial.begin(115200);
#endif
}

void loop() {
  drainSbusBuffer();

  unsigned long now = millis();
  if (now - lastValidSbusMs > FAILSAFE_TIMEOUT_MS) {
    inFailsafe = true;
    outThr = 0;
    outYaw = 63;
    outPit = 63;
  }

  if (now - lastPacketMs >= PACKET_INTERVAL_MS) {
    lastPacketMs = now;

    if (outThr > 0 && !inFailsafe) {
      zeroThrStartMs = 0;
      irMuted = false;
      sendSymaPacket(outYaw, outPit, outThr, outTrim);
    } else if (!irMuted) {
      if (zeroThrStartMs == 0) {
        zeroThrStartMs = now;
      }

      if (now - zeroThrStartMs < IR_MUTE_DELAY_MS) {
        sendSymaPacket(inFailsafe ? 63 : outYaw, inFailsafe ? 63 : outPit, 0, outTrim);
      } else {
        carrierOff();
        irMuted = true;
      }
    } else {
      carrierOff();
    }

#if DEBUG_SERIAL
    static uint8_t dbgDiv = 0;
    if (++dbgDiv >= 4) {
      dbgDiv = 0;
      if (Serial && Serial.availableForWrite() >= 48) {
        char line[48];
        int n = snprintf(line, sizeof(line), "FS:%u IR:%s T:%u Y:%u P:%u\r\n",
                         inFailsafe ? 1 : 0,
                         (outThr > 0 && !inFailsafe) ? "ON" : (irMuted ? "MT" : "WT"),
                         outThr, outYaw, outPit);
        if (n > 0) {
          Serial.write((const uint8_t *)line, (size_t)n);
        }
      }
    }
#endif
  }
}
