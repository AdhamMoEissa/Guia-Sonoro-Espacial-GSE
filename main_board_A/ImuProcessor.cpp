#include "ImuProcessor.h"

#include <Arduino.h>
#include <math.h>

// ICM-20600 / MPU-6050 register map (subset).
static constexpr uint8_t REG_SMPLRT_DIV = 0x19;
static constexpr uint8_t REG_CONFIG = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
static constexpr uint8_t REG_PWR_MGMT_2 = 0x6C;
static constexpr uint8_t REG_WHO_AM_I = 0x75;

static inline int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

bool ImuProcessor::writeReg(uint8_t reg, uint8_t value) {
  if (_wire == nullptr) return false;
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  return _wire->endTransmission() == 0;
}

bool ImuProcessor::readBytes(uint8_t reg, uint8_t* buffer, size_t length) {
  if (_wire == nullptr) return false;
  _wire->beginTransmission(_address);
  _wire->write(reg);
  if (_wire->endTransmission(true) != 0) return false;
  const size_t got = _wire->requestFrom(static_cast<int>(_address), static_cast<int>(length));
  if (got != length) return false;
  for (size_t i = 0; i < length; ++i) {
    buffer[i] = static_cast<uint8_t>(_wire->read());
  }
  return true;
}

bool ImuProcessor::readRaw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy,
                           int16_t& gz) {
  uint8_t raw[14];
  if (!readBytes(REG_ACCEL_XOUT_H, raw, sizeof(raw))) return false;

  ax = be16(&raw[0]);
  ay = be16(&raw[2]);
  az = be16(&raw[4]);
  // raw[6..7] = temperature
  gx = be16(&raw[8]);
  gy = be16(&raw[10]);
  gz = be16(&raw[12]);
  return true;
}

bool ImuProcessor::calibrateGyro() {
  float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
  uint16_t good = 0;

  for (uint16_t i = 0; i < IMU_CALIBRATION_SAMPLES; ++i) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(ax, ay, az, gx, gy, gz)) {
      sumX += gx;
      sumY += gy;
      sumZ += gz;
      ++good;
    }
    delay(4);
  }

  if (good < IMU_CALIBRATION_SAMPLES / 2) {
    return false;
  }

  _gyroBiasX = sumX / good;
  _gyroBiasY = sumY / good;
  _gyroBiasZ = sumZ / good;
  return true;
}

bool ImuProcessor::begin(TwoWire& wire, uint8_t address) {
  _wire = &wire;
  _address = address;
  _online = false;

  _wire->beginTransmission(_address);
  const uint8_t ackErr = _wire->endTransmission();
  if (ackErr != 0) {
    Serial.printf("[IMU] no ACK at 0x%02X (Wire err=%u)\n", _address, ackErr);
    const uint8_t altAddr = (_address == 0x69) ? 0x68 : 0x69;
    _wire->beginTransmission(altAddr);
    if (_wire->endTransmission() == 0) {
      Serial.printf("[IMU] found device at fallback address 0x%02X\n", altAddr);
      _address = altAddr;
    } else {
      return false;
    }
  }

  uint8_t whoAmI = 0;
  if (!readBytes(REG_WHO_AM_I, &whoAmI, 1)) {
    Serial.printf("[IMU] failed to read WHO_AM_I at 0x%02X\n", _address);
    return false;
  }
  // ICM-20600 reports 0x11; MPU-6050 reports 0x68; MPU-6500/clones report 0x70/0x71/0x72/0x98.
  if (whoAmI != 0x11 && whoAmI != 0x68 && whoAmI != 0x70 &&
      whoAmI != 0x71 && whoAmI != 0x72 && whoAmI != 0x98) {
    Serial.printf("[IMU] unexpected WHO_AM_I=0x%02X at 0x%02X\n", whoAmI, _address);
    return false;
  }
  Serial.printf("[IMU] detected %s (WHO_AM_I=0x%02X) at 0x%02X\n",
                (whoAmI == 0x11) ? "ICM-20600" : "MPU-6050/clone",
                whoAmI, _address);

  auto writeChecked = [this](uint8_t reg, uint8_t val) -> bool {
    if (!writeReg(reg, val)) {
      Serial.printf("[IMU] config write failed at reg 0x%02X\n", reg);
      return false;
    }
    return true;
  };

  if (!writeChecked(REG_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
  if (!writeChecked(REG_PWR_MGMT_1, 0x01)) return false;  // PLL with X gyro reference
  if (!writeChecked(REG_PWR_MGMT_2, 0x00)) return false;  // enable all accel + gyro axes
  if (!writeChecked(REG_SMPLRT_DIV, 0x04)) return false;      // 200 Hz with DLPF on
  if (!writeChecked(REG_CONFIG, IMU_DLPF_CFG)) return false;  // ~44/42 Hz
  if (!writeChecked(REG_GYRO_CONFIG, static_cast<uint8_t>(IMU_GYRO_FS_SEL << 3))) return false;
  if (!writeChecked(REG_ACCEL_CONFIG, 0x00)) return false;  // +/-2 g
  if (whoAmI == 0x11 || whoAmI == 0x70 || whoAmI == 0x71) {
    if (!writeChecked(REG_ACCEL_CONFIG2, 0x03)) return false;  // ~44.8 Hz accel DLPF, 1 kHz
  }

  delay(IMU_CALIBRATION_SETTLE_MS);
  if (!calibrateGyro()) {
    Serial.println("[IMU] gyro calibration failed (I2C read error)");
    return false;
  }

  _lastUpdateUs = micros();
  _pitch = 0.0f;
  _roll = 0.0f;
  _magIndex = 0;
  _magCount = 0;
  _state = ImuState();
  _state.valid = true;
  _state.timestampMs = millis();
  _online = true;
  return true;
}

void ImuProcessor::classifyMotion(uint32_t nowMs, float yawRate) {
  MotionState candidate = MotionState::STATIONARY;

  if (fabsf(yawRate) > IMU_YAW_SCANNING_DPS) {
    candidate = MotionState::HEAD_SCANNING;
  } else if (_state.accelVariance > IMU_WALKING_VARIANCE) {
    candidate = MotionState::WALKING;
  }

  if (candidate == _state.motion) {
    _pendingMotion = candidate;
    return;
  }

  if (candidate != _pendingMotion) {
    _pendingMotion = candidate;
    _pendingSinceMs = nowMs;
    return;
  }

  if ((nowMs - _pendingSinceMs) >= IMU_MOTION_DEBOUNCE_MS) {
    _state.motion = candidate;
  }
}

bool ImuProcessor::update() {
  if (!_online || _wire == nullptr) {
    return false;
  }

  int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
  if (!readRaw(rawAx, rawAy, rawAz, rawGx, rawGy, rawGz)) {
    _state.valid = false;
    return false;
  }

  const uint32_t nowUs = micros();
  float dt = (nowUs - _lastUpdateUs) / 1000000.0f;
  _lastUpdateUs = nowUs;
  if (dt < 0.002f) dt = 0.002f;
  if (dt > 0.100f) dt = 0.100f;

  const float ax = rawAx / IMU_ACCEL_LSB_PER_G;
  const float ay = rawAy / IMU_ACCEL_LSB_PER_G;
  const float az = rawAz / IMU_ACCEL_LSB_PER_G;

  const float gx = (rawGx - _gyroBiasX) / IMU_GYRO_LSB_PER_DPS;
  const float gy = (rawGy - _gyroBiasY) / IMU_GYRO_LSB_PER_DPS;
  const float gz = (rawGz - _gyroBiasZ) / IMU_GYRO_LSB_PER_DPS;

  constexpr float kRadToDeg = 57.29577951308232f;

  const float accPitch =
      atan2f(IMU_PITCH_ACCEL_SIGN * ax, sqrtf(ay * ay + az * az)) * kRadToDeg;
  const float accRoll = atan2f(IMU_ROLL_ACCEL_SIGN * ay, az) * kRadToDeg;

  _pitch = IMU_COMP_ALPHA * (_pitch + IMU_GYRO_PITCH_SIGN * gy * dt) +
           (1.0f - IMU_COMP_ALPHA) * accPitch;
  _roll = IMU_COMP_ALPHA * (_roll + IMU_GYRO_ROLL_SIGN * gx * dt) +
          (1.0f - IMU_COMP_ALPHA) * accRoll;

  // Rolling variance of acceleration magnitude.
  const float magnitude = sqrtf(ax * ax + ay * ay + az * az);
  _magRing[_magIndex] = magnitude;
  _magIndex = static_cast<uint8_t>((_magIndex + 1) % kMagWindow);
  if (_magCount < kMagWindow) ++_magCount;

  float mean = 0.0f;
  for (uint8_t i = 0; i < _magCount; ++i) mean += _magRing[i];
  mean /= _magCount;

  float variance = 0.0f;
  for (uint8_t i = 0; i < _magCount; ++i) {
    const float d = _magRing[i] - mean;
    variance += d * d;
  }
  variance /= _magCount;

  const uint32_t nowMs = millis();
  _state.pitchDeg = _pitch;
  _state.rollDeg = _roll;
  _state.yawRateDegPerSec = gz;
  _state.accelVariance = variance;
  _state.valid = true;
  _state.timestampMs = nowMs;

  classifyMotion(nowMs, gz);
  return true;
}
