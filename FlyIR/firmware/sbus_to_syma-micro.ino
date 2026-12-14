// ============================================================================
// SBUS (ELRS / S-FHSS) to Syma S107G 38 kHz IR Relay — Arduino Micro (ATmega32U4)
// Mode 2 (AETR) Mapping | Direct CR8 Inverted SBUS -> Pin 0 (RX / Serial1)
//
// Safety & Timing Fixes Included:
//   1. Strict 7-bit clamping (0..127) to prevent ELRS yaw overflow/wrap
//   2. ~5% throttle cutoff deadband (mapped <= 6 forced to hard 0)
//   3. Zero-throttle IR mute: sends 3 hard-zero stop packets on drop to 0% or
//      failsafe, then holds IR carrier OFF so bit-slip cannot spin rotors
//   4. Interrupt-shielded IR bursts (noInterrupts/interrupts) to prevent USB
//      and Serial1 ISR jitter from stretching 320 us / 300 us / 660 us pulses
//   5. Full Serial1 buffer drain each loop to eliminate stale-frame pitch lag
//   6. Widened bit-'1' off-gap (660 us vs 300 us) for close-range IR AGC margin
// ============================================================================

#include <Arduino.h>

// -------------------- USER CONFIGURATION --------------------
#define DEBUG_SERIAL        false   // Set to false after QA for normal flight
#define CHANNEL_B           false  // false = Syma Channel A, true = Syma Channel B

// Channel inversion toggles (flip to true if an axis moves backward)
#define INVERT_YAW          false
#define INVERT_PITCH        false

// SBUS nominal range (standard FrSky / ELRS 172..1811)
const int SBUS_MIN          = 172;
const int SBUS_MAX          = 1811;

// Safety thresholds
const uint8_t THR_DEADBAND  = 6;     // ~5% of 127; values <= 6 force hard 0 throttle
const uint8_t STOP_PACKETS  = 3;     // Number of THR:0 packets sent before muting IR
const unsigned long FAILSAFE_TIMEOUT_MS = 250; // Cut throttle if no valid SBUS for 250 ms

// Hardware pins & timing
const uint8_t IR_PIN        = 9;     // OC1A (Timer1 hardware 38 kHz carrier on PB5)
const unsigned long PACKET_INTERVAL_MS  = CHANNEL_B ? 165 : 108; // ~120ms / ~180ms total period incl. ~12ms burst
// ------------------------------------------------------------

// SBUS parser state
uint8_t sbusBuf[25];
uint8_t sbusIdx    = 0;
bool    sbusSynced = false;

// Live control values (7-bit: 0..127)
uint8_t outThr  = 0;
uint8_t outYaw  = 63;
uint8_t outPit  = 63;
uint8_t outTrim = 63;

unsigned long lastValidSbusMs = 0;
unsigned long lastPacketMs    = 0;
bool    inFailsafe      = true;
uint8_t zeroPacketsSent = STOP_PACKETS; // Start muted on boot so rotors stay off

// -------------------- 38 kHz HARDWARE CARRIER (TIMER1) --------------------
void setupCarrier38kHz() {
  pinMode(IR_PIN, OUTPUT);
  digitalWrite(IR_PIN, LOW);

  // Timer1 CTC mode, prescaler = 1 (16 MHz)
  // f = 16,000,000 / (2 * (OCR1A + 1)) -> OCR1A = 209 gives 38.095 kHz
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS10);
  OCR1A  = 209;
  TCNT1  = 0;
}

inline void carrierOn() {
  TCNT1  = 0;
  TCCR1A = (1 << COM1A0); // Toggle OC1A (Pin 9) on compare match
}

inline void carrierOff() {
  TCCR1A = 0;
  PORTB &= ~(1 << PB5);   // Force Pin 9 (PB5) LOW immediately
}

// -------------------- SYMA S107G IR TRANSMITTER --------------------
void sendSymaByte(uint8_t b) {
  for (int8_t i = 7; i >= 0; i--) {
    carrierOn();
    delayMicroseconds(320);
    carrierOff();
    if (b & (1 << i)) {
      delayMicroseconds(660); // Bit '1' (wider margin against IR receiver pulse-stretching)
    } else {
      delayMicroseconds(300); // Bit '0'
    }
  }
}

void sendSymaPacket(uint8_t yaw, uint8_t pit, uint8_t thr, uint8_t trim) {
  // Enforce strict 7-bit bounds before framing
  yaw  &= 0x7F;
  pit  &= 0x7F;
  thr  &= 0x7F;
  trim &= 0x7F;

  if (CHANNEL_B) {
    thr |= 0x80; // Bit 7 selects Channel B
  }

  // Block USB and Serial1 interrupts during the ~12 ms IR burst
  // so 320 us / 300 us / 660 us pulse widths cannot be stretched.
  noInterrupts();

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

  interrupts();
}

// -------------------- SBUS DECODER --------------------
void parseSbusFrame(const uint8_t *f) {
  // Check SBUS failsafe flag (bit 3 of flags byte 23)
  bool rxFailsafe = (f[23] & 0x08) != 0;

  if (rxFailsafe) {
    inFailsafe = true;
    outThr = 0;
    outYaw = 63;
    outPit = 63;
    return;
  }

  // Unpack Mode 2 AETR channels (11-bit each, explicit uint16_t casts)
  // Ch0 = Ail (unused), Ch1 = Ele (Pitch), Ch2 = Thr, Ch3 = Rud (Yaw)
  uint16_t chPit = (((uint16_t)f[2] >> 3) | ((uint16_t)f[3] << 5)) & 0x07FF;
  uint16_t chThr = (((uint16_t)f[3] >> 6) | ((uint16_t)f[4] << 2) | ((uint16_t)f[5] << 10)) & 0x07FF;
  uint16_t chYaw = (((uint16_t)f[5] >> 1) | ((uint16_t)f[6] << 7)) & 0x07FF;

  // Map and strictly clamp to 0..127 (prevents 7-bit overflow/wrap)
  long rawThr = map((long)chThr, SBUS_MIN, SBUS_MAX, 0, 127);
  long rawYaw = map((long)chYaw, SBUS_MIN, SBUS_MAX, INVERT_YAW ? 127 : 0, INVERT_YAW ? 0 : 127);
  long rawPit = map((long)chPit, SBUS_MIN, SBUS_MAX, INVERT_PITCH ? 127 : 0, INVERT_PITCH ? 0 : 127);

  uint8_t thr = (uint8_t)constrain(rawThr, 0, 127);
  uint8_t yaw = (uint8_t)constrain(rawYaw, 0, 127);
  uint8_t pit = (uint8_t)constrain(rawPit, 0, 127);

  // ~5% throttle cutoff deadband
  if (thr <= THR_DEADBAND) {
    thr = 0;
  }

  outThr = thr;
  outYaw = yaw;
  outPit = pit;
  inFailsafe = false;
  lastValidSbusMs = millis();
}

void drainSbusBuffer() {
  // Drain all waiting bytes so we always act on the newest frame
  while (Serial1.available() > 0) {
    uint8_t b = Serial1.read();

    if (!sbusSynced) {
      if (b == 0x0F) {
        sbusBuf[0] = b;
        sbusIdx = 1;
        sbusSynced = true;
      }
    } else {
      sbusBuf[sbusIdx++] = b;
      if (sbusIdx == 25) {
        sbusSynced = false;
        sbusIdx = 0;
        // Valid footer byte (0x00 for standard SBUS)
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

#if DEBUG_SERIAL
  Serial.begin(115200);
#endif
}

void loop() {
  // 1. Always drain incoming SBUS frames first
  drainSbusBuffer();

  // 2. Enforce RF link timeout failsafe
  unsigned long now = millis();
  if (now - lastValidSbusMs > FAILSAFE_TIMEOUT_MS) {
    inFailsafe = true;
    outThr = 0;
    outYaw = 63;
    outPit = 63;
  }

  // 3. Broadcast Syma IR packet on fixed cadence (or mute at 0% throttle)
  if (now - lastPacketMs >= PACKET_INTERVAL_MS) {
    lastPacketMs = now;
    bool irActive = false;

    if (outThr > 0 && !inFailsafe) {
      // Active flight: reset mute counter and transmit normally
      zeroPacketsSent = 0;
      sendSymaPacket(outYaw, outPit, outThr, outTrim);
      irActive = true;
    } else if (zeroPacketsSent < STOP_PACKETS) {
      // Just dropped to 0% or failsafe: send 3 hard-zero packets to stop motors immediately
      sendSymaPacket(63, 63, 0, outTrim);
      zeroPacketsSent++;
      irActive = true;
    } else {
      // Idle at 0% throttle: keep IR LED completely off so bit-slip cannot spin blades
      carrierOff();
    }

#if DEBUG_SERIAL
    // Print only after the IR burst completes
    if (Serial) {
      Serial.print(F("FS:"));
      Serial.print(inFailsafe ? 1 : 0);
      Serial.print(F(" IR:"));
      Serial.print(irActive ? F("ON  ") : F("MUTE"));
      Serial.print(F(" THR:"));
      Serial.print(outThr);
      Serial.print(F(" YAW:"));
      Serial.print(outYaw);
      Serial.print(F(" PIT:"));
      Serial.println(outPit);
    }
#endif
  }
}
