#include <Wire.h>
#include "Adafruit_DRV2605.h"

Adafruit_DRV2605 drv;

// Protocol from the PC:
//   0                    -> motor off
//   128..251             -> play library effect (byte - 128), e.g. 129 = Strong Click
//   0xFF, level, hz      -> texture: pulse the motor at `hz` pulses/second,
//                           strength `level` (1..127). hz = 0 means constant buzz.
//
// The PC streams the texture packet ~50 times per second. If nothing arrives
// for WATCHDOG_MS, the motor is stopped automatically.

const unsigned long WATCHDOG_MS = 250;
const uint8_t HEADER = 0xFF;

bool rtpMode = false;
bool active = false;
uint8_t lastWritten = 255;     // last value written to the real-time register
unsigned long lastRx = 0;

// texture pattern
uint8_t patLevel = 0;
uint8_t patHz = 0;
bool pulseOn = false;
unsigned long nextToggleUs = 0;

// packet parser
uint8_t parseState = 0;        // 0 = idle, 1 = expect level, 2 = expect hz
uint8_t tmpLevel = 0;

void writeRtp(uint8_t v) {
  if (v != lastWritten) {
    drv.setRealtimeValue(v);
    lastWritten = v;
  }
}

void enterRtp() {
  if (!rtpMode) {
    drv.setMode(DRV2605_MODE_REALTIME);
    rtpMode = true;
    lastWritten = 255;         // force the next write
  }
}

void enterLibrary() {
  if (rtpMode) {
    drv.setRealtimeValue(0);
    drv.setMode(DRV2605_MODE_INTTRIG);
    rtpMode = false;
  }
}

void stopMotor() {
  if (rtpMode) writeRtp(0);
  else drv.stop();
  active = false;
  patLevel = 0;
  patHz = 0;
  pulseOn = false;
}

void handleByte(uint8_t b) {
  if (b == HEADER) { parseState = 1; return; }          // (re)start a packet

  if (parseState == 1) { tmpLevel = b; parseState = 2; return; }

  if (parseState == 2) {
    parseState = 0;
    if (tmpLevel > 127) tmpLevel = 127;
    if (tmpLevel == 0) { stopMotor(); return; }
    enterRtp();
    if (!active) { nextToggleUs = micros(); pulseOn = false; }
    patLevel = tmpLevel;
    patHz = b;
    active = true;
    return;
  }

  if (b == 0) {
    if (active || patLevel) stopMotor();
  } else if (b >= 128 && b <= 251) {
    enterLibrary();
    drv.setWaveform(0, b - 128);
    drv.setWaveform(1, 0);
    drv.go();
    active = false;
    patLevel = 0;
    patHz = 0;
  }
}

void setup() {
  Serial.begin(115200);                  // must match the C++ side
  if (!drv.begin()) {
    while (1) delay(10);                 // DRV2605 not found: check wiring
  }
  drv.selectLibrary(1);                  // ERM library (use 6 for an LRA)
  drv.useERM();                          // change to drv.useLRA() for an LRA motor
  drv.setMode(DRV2605_MODE_INTTRIG);
  lastRx = millis();
}

void loop() {
  while (Serial.available() > 0) {
    lastRx = millis();
    handleByte(Serial.read());
  }

  // generate the texture pulses
  if (active && rtpMode) {
    if (patHz == 0) {
      writeRtp(patLevel);                // constant buzz
    } else {
      unsigned long nowUs = micros();
      if ((long)(nowUs - nextToggleUs) >= 0) {
        pulseOn = !pulseOn;
        writeRtp(pulseOn ? patLevel : 0);
        nextToggleUs = nowUs + 500000UL / patHz;   // half period
      }
    }
  }

  // watchdog: PC went quiet -> stop
  if (active && (millis() - lastRx > WATCHDOG_MS)) {
    stopMotor();
  }
}