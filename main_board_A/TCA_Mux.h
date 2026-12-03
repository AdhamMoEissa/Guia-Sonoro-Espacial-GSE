#ifndef TCA_MUX_H
#define TCA_MUX_H

#include <Arduino.h>
#include <Wire.h>

#include "Config.h"

#define TCA9548A_DEFAULT_ADDR 0x70

// Selects one I2C channel (0-7) on the TCA9548A. Returns false when the mux
// did not acknowledge, so callers can surface a bus fault instead of silently
// reading from a floating bus.
inline bool selectTCAChannel(uint8_t channel, uint8_t muxAddr = TCA9548A_DEFAULT_ADDR) {
  if (channel > 7) return false;
  Wire.beginTransmission(muxAddr);
  Wire.write(static_cast<uint8_t>(1u << channel));
  return Wire.endTransmission() == 0;
}

// Disconnects all downstream channels.
inline bool deselectTCAChannel(uint8_t muxAddr = TCA9548A_DEFAULT_ADDR) {
  Wire.beginTransmission(muxAddr);
  Wire.write(static_cast<uint8_t>(0));
  return Wire.endTransmission() == 0;
}

// Best-effort I2C bus recovery: clock SCL nine times with SDA released, issue a
// STOP, then re-initialise Wire. Safe to call at most a few times per second.
inline void i2cBusRecover(uint8_t sdaPin, uint8_t sclPin, uint32_t clockHz) {
  Wire.end();

  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT);
  digitalWrite(sclPin, HIGH);
  delayMicroseconds(5);

  for (int i = 0; i < 9; ++i) {
    digitalWrite(sclPin, LOW);
    delayMicroseconds(5);
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(5);
  }

  // Generate a STOP condition: SDA low while SCL high, then SDA high.
  pinMode(sdaPin, OUTPUT);
  digitalWrite(sdaPin, LOW);
  delayMicroseconds(5);
  digitalWrite(sclPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(sdaPin, HIGH);
  delayMicroseconds(5);

  pinMode(sdaPin, INPUT_PULLUP);
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(clockHz);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

#endif  // TCA_MUX_H
