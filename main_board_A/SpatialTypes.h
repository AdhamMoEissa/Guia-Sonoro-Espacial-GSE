#ifndef GSE_SPATIAL_TYPES_H
#define GSE_SPATIAL_TYPES_H

// Shared POD types used by the sensor, fusion and sonification layers.
// Deliberately free of Arduino/FreeRTOS dependencies.

#include <stdint.h>
#include "Audio_Config.h"
#include "Config.h"

// ----------------------------------------------------------------------------
// Sectors
// ----------------------------------------------------------------------------
enum class SectorId : uint8_t {
  FRONT = 0,
  FRONT_LEFT = 1,
  FRONT_RIGHT = 2,
  LEFT = 3,
  RIGHT = 4,
  REAR = 5,
  COUNT = 6
};

static constexpr uint8_t kSectorCount = static_cast<uint8_t>(SectorId::COUNT);

// Nominal mounting angle of each sector: 0 = front, +90 = right, 180 = rear.
static constexpr int16_t kSectorAngleDeg[kSectorCount] = {0, -45, 45, -90, 90, 180};

inline uint8_t sectorIndex(SectorId id) { return static_cast<uint8_t>(id); }

inline uint32_t sectorBit(SectorId id) { return 1u << sectorIndex(id); }

// ----------------------------------------------------------------------------
// IMU
// ----------------------------------------------------------------------------
enum class MotionState : uint8_t {
  STATIONARY = 0,
  WALKING = 1,
  HEAD_SCANNING = 2
};

struct ImuState {
  float pitchDeg = 0.0f;          // + looking up, - looking down
  float rollDeg = 0.0f;           // + tilting right, - tilting left
  float yawRateDegPerSec = 0.0f;  // + turning left? sign documented in driver
  float accelVariance = 0.0f;     // rolling variance of |a| in g^2
  MotionState motion = MotionState::STATIONARY;
  bool valid = false;
  uint32_t timestampMs = 0;
};

// ----------------------------------------------------------------------------
// Sector fusion output
// ----------------------------------------------------------------------------
struct SectorState {
  SectorId id = SectorId::FRONT;
  int16_t angleDeg = 0;         // nominal mounting azimuth
  int16_t targetAzimuthDeg = 0; // measured target azimuth (front grid)
  uint16_t rawDistMm = 0;
  uint16_t filteredDistMm = 0;
  uint8_t zone = 0;  // 0 = silent/clear, 5 = critical
  bool frameReceived = false;  // a sensor frame was processed recently
  bool targetValid = false;    // frame contained a trustworthy target
  bool online = false;         // sensor initialized / responsive
  bool stale = true;           // online but no frame within SENSOR_STALE_MS
  bool isHeadHazard = false;
  uint32_t lastFrameMs = 0;
  uint32_t lastValidMs = 0;
  uint16_t faultCount = 0;
};

// ----------------------------------------------------------------------------
// Raw front grid frame
// ----------------------------------------------------------------------------
struct GridReading {
  uint16_t distanceMm[FRONT_GRID_ROWS * FRONT_GRID_COLS] = {0};
  uint8_t targetStatus[FRONT_GRID_ROWS * FRONT_GRID_COLS] = {0};
  uint8_t nbTargets[FRONT_GRID_ROWS * FRONT_GRID_COLS] = {0};
  uint32_t timestampMs = 0;
  bool frameValid = false;
};

// ----------------------------------------------------------------------------
// Immutable snapshot shared between the sensor task and consumers
// ----------------------------------------------------------------------------
struct SpatialSnapshot {
  SectorState sectors[kSectorCount];
  ImuState imu;
  uint32_t timestampMs = 0;
  uint8_t onlineMask = 0;
  uint8_t validMask = 0;
  uint8_t staleMask = 0;
  bool imuOnline = false;
  bool degraded = false;  // any required sensor offline/stale
  uint16_t busFaults = 0;
  uint16_t droppedFrames = 0;
};

// ----------------------------------------------------------------------------
// Voice request produced by the sonification engine
// ----------------------------------------------------------------------------
struct VoiceCommand {
  float freqHz = 440.0f;
  WaveMix mix = WAVE_SINE;
  uint16_t attackMs = SONIFY_ATTACK_MS;
  uint16_t decayMs = 90;
  bool expDecay = true;
  uint8_t priority = 1;      // 0 ambient, 1 warning, 2 critical/fault
  int16_t azimuthDeg = 0;    // pan angle, ignored when omni is true
  float amplitude = 0.5f;    // linear 0..1, applied on top of pan gains
  bool omni = false;         // feed all four speakers equally (system cues)
};

#endif  // GSE_SPATIAL_TYPES_H
