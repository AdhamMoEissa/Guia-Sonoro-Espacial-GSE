#ifndef IMU_PROCESSOR_H
#define IMU_PROCESSOR_H

// Minimal, dependency-free MPU-6050 driver + complementary filter.
// Runs on the sensor task; never called from the audio path.

#include <Arduino.h>
#include <Wire.h>

#include "Config.h"
#include "SpatialTypes.h"

class ImuProcessor {
 public:
  bool begin(TwoWire& wire = Wire, uint8_t address = IMU_I2C_ADDR);
  bool update();

  const ImuState& state() const { return _state; }
  bool online() const { return _online; }

  // Pitch used for ground-plane rejection (0 when the IMU is unavailable).
  float pitchDeg() const { return _online ? _state.pitchDeg : 0.0f; }

 private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readBytes(uint8_t reg, uint8_t* buffer, size_t length);
  bool readRaw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz);
  bool calibrateGyro();
  void classifyMotion(uint32_t nowMs, float yawRate);

  TwoWire* _wire = nullptr;
  uint8_t _address = IMU_I2C_ADDR;
  bool _online = false;

  float _gyroBiasX = 0.0f;
  float _gyroBiasY = 0.0f;
  float _gyroBiasZ = 0.0f;

  float _pitch = 0.0f;
  float _roll = 0.0f;
  uint32_t _lastUpdateUs = 0;

  // 500 ms rolling window of |a| at 50 Hz (32 slots with headroom).
  static constexpr uint8_t kMagWindow = 32;
  float _magRing[kMagWindow] = {0};
  uint8_t _magIndex = 0;
  uint8_t _magCount = 0;

  MotionState _pendingMotion = MotionState::STATIONARY;
  uint32_t _pendingSinceMs = 0;

  ImuState _state;
};

#endif  // IMU_PROCESSOR_H
