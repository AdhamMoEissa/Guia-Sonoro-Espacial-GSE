#include "Spatial_Nav.h"

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "ImuProcessor.h"
#include "Multizone_ToF.h"
#include "SectorManager.h"
#include "Single_Zone_ToF.h"
#include "TCA_Mux.h"
#include "Ultrasonic.h"

// ----------------------------------------------------------------------------
// Hardware instances
// ----------------------------------------------------------------------------
static MultizoneToF s_front(MUX_CH_FRONT);
static SingleZoneToF s_frontLeft(MUX_CH_FL, "Front-Left");
static SingleZoneToF s_frontRight(MUX_CH_FR, "Front-Right");
static SingleZoneToF s_rear(MUX_CH_REAR, "Rear");

static Ultrasonic s_leftUltrasonic(PIN_US_LEFT_TRIG, PIN_US_LEFT_ECHO);
static Ultrasonic s_rightUltrasonic(PIN_US_RIGHT_TRIG, PIN_US_RIGHT_ECHO);

static ImuProcessor s_imu;
static SectorManager s_fusion;

// ----------------------------------------------------------------------------
// Runtime state
// ----------------------------------------------------------------------------
struct InitState {
  bool online = false;
  uint32_t lastAttemptMs = 0;
};

static InitState s_frontInit;
static InitState s_flInit;
static InitState s_frInit;
static InitState s_rearInit;
static InitState s_imuInit;

static SemaphoreHandle_t s_snapshotMutex = nullptr;
static SpatialSnapshot s_snapshot;
static volatile bool s_snapshotReady = false;
static volatile bool s_taskStarted = false;

static uint32_t s_lastMuxRecoveryMs = 0;
static uint16_t s_lastObservedFaults = 0;

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------
static bool tryInitFront(uint32_t now) {
  if (s_frontInit.online) return true;
  if (now - s_frontInit.lastAttemptMs < SENSOR_RETRY_MS) return false;
  s_frontInit.lastAttemptMs = now;

  Serial.println("[ToF] initialising front VL53L5CX (8x8)...");
  if (!s_front.init()) {
    Serial.println("[ToF] front VL53L5CX FAILED");
    return false;
  }
  s_frontInit.online = true;
  s_fusion.setOnline(SectorId::FRONT, true);
  Serial.println("[ToF] front VL53L5CX ready");
  return true;
}

static bool tryInitSingle(InitState& state, SingleZoneToF& sensor, SectorId id, uint32_t now) {
  if (state.online) return true;
  if (now - state.lastAttemptMs < SENSOR_RETRY_MS) return false;
  state.lastAttemptMs = now;

  Serial.printf("[ToF] initialising %s VL53L1X...\n", sensor.getLabel());
  if (!sensor.init()) {
    Serial.printf("[ToF] %s VL53L1X FAILED\n", sensor.getLabel());
    return false;
  }
  state.online = true;
  s_fusion.setOnline(id, true);
  Serial.printf("[ToF] %s VL53L1X ready\n", sensor.getLabel());
  return true;
}

static void tryInitImu(uint32_t now) {
  if (!IMU_ENABLED || s_imuInit.online) return;
  if (now - s_imuInit.lastAttemptMs < SENSOR_RETRY_MS) return;
  s_imuInit.lastAttemptMs = now;

  Serial.println("[IMU] initialising IMU (ICM-20600/MPU-6050)...");
  deselectTCAChannel();
  if (!s_imu.begin(Wire, IMU_I2C_ADDR)) {
    Serial.println("[IMU] IMU init FAILED (tilt compensation disabled)");
    return;
  }
  s_imuInit.online = true;
  s_fusion.setImu(s_imu.state());
  Serial.println("[IMU] IMU ready");
}

static void maybeRecoverBus(uint32_t now, uint16_t observedFaults) {
  if (observedFaults == s_lastObservedFaults) return;
  if (now - s_lastMuxRecoveryMs < MUX_RECOVERY_INTERVAL_MS) return;

  s_lastMuxRecoveryMs = now;
  s_lastObservedFaults = observedFaults;
  s_fusion.noteBusFault();
  Serial.println("[I2C] attempting bus recovery");
  i2cBusRecover(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
}

// ----------------------------------------------------------------------------
// Sensor task
// ----------------------------------------------------------------------------
static void sensorTaskLoop(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t cycle = 0;

  for (;;) {
    const uint32_t now = millis();

    // --- IMU at 50 Hz -------------------------------------------------------
    if (IMU_ENABLED) {
      tryInitImu(now);
      if (s_imu.online()) {
        deselectTCAChannel();
        if (s_imu.update()) {
          s_fusion.setImu(s_imu.state());
        } else {
          ImuState stale = s_imu.state();
          stale.valid = false;
          s_fusion.setImu(stale);
        }
      }
    }

    // --- Retry failed optical sensors at a bounded rate ---------------------
    tryInitFront(now);
    tryInitSingle(s_flInit, s_frontLeft, SectorId::FRONT_LEFT, now);
    tryInitSingle(s_frInit, s_frontRight, SectorId::FRONT_RIGHT, now);
    tryInitSingle(s_rearInit, s_rear, SectorId::REAR, now);

    // --- Front 8x8 grid (up to 15 Hz) ---------------------------------------
    if (s_frontInit.online) {
      GridReading grid;
      if (s_front.readGrid(grid)) {
        s_fusion.updateFrontGrid(grid, now);
      }
    }

    // --- Single-zone ToF sensors -------------------------------------------
    uint16_t distance = 0;

    if (s_flInit.online) {
      const SingleZoneResult r = s_frontLeft.read(distance);
      if (r != SingleZoneResult::NO_DATA) {
        s_fusion.updateSingle(SectorId::FRONT_LEFT, true, r == SingleZoneResult::VALID, distance,
                              now);
      }
    }
    if (s_frInit.online) {
      const SingleZoneResult r = s_frontRight.read(distance);
      if (r != SingleZoneResult::NO_DATA) {
        s_fusion.updateSingle(SectorId::FRONT_RIGHT, true, r == SingleZoneResult::VALID, distance,
                              now);
      }
    }
    if (s_rearInit.online) {
      const SingleZoneResult r = s_rear.read(distance);
      if (r != SingleZoneResult::NO_DATA) {
        s_fusion.updateSingle(SectorId::REAR, true, r == SingleZoneResult::VALID, distance, now);
      }
    }

    // --- Ultrasonic flanks (staggered 60 ms apart to avoid cross-talk) ------
    const uint32_t usSlot = cycle % (US_READ_EVERY_N_CYCLES * 2u);
    if (usSlot == 0) {
      const bool echo = s_leftUltrasonic.read(distance);
      s_fusion.updateSingle(SectorId::LEFT, true, echo, echo ? distance : US_MAX_RANGE_MM, now);
    } else if (usSlot == US_READ_EVERY_N_CYCLES) {
      const bool echo = s_rightUltrasonic.read(distance);
      s_fusion.updateSingle(SectorId::RIGHT, true, echo, echo ? distance : US_MAX_RANGE_MM, now);
    }

    s_fusion.updateHealth(now);

    const uint16_t observedFaults =
        static_cast<uint16_t>(s_front.faultCount() + s_frontLeft.faultCount() +
                              s_frontRight.faultCount() + s_rear.faultCount());
    maybeRecoverBus(now, observedFaults);

    // --- Publish snapshot ---------------------------------------------------
    SpatialSnapshot next;
    s_fusion.buildSnapshot(next, now);

    if (xSemaphoreTake(s_snapshotMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      s_snapshot = next;
      s_snapshotReady = true;
      xSemaphoreGive(s_snapshotMutex);
    }

    ++cycle;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SENSOR_LOOP_PERIOD_MS));
  }
}

// ----------------------------------------------------------------------------
// Public API
// ----------------------------------------------------------------------------
bool spatialInit() {
  if (s_snapshotMutex != nullptr) return true;

  s_snapshotMutex = xSemaphoreCreateMutex();
  if (s_snapshotMutex == nullptr) {
    Serial.println("[ERR] could not create snapshot mutex");
    return false;
  }

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  s_fusion.begin();
  s_leftUltrasonic.begin();
  s_rightUltrasonic.begin();

  const uint32_t now = millis();
  s_frontInit.lastAttemptMs = now - SENSOR_RETRY_MS;
  s_flInit.lastAttemptMs = now - SENSOR_RETRY_MS;
  s_frInit.lastAttemptMs = now - SENSOR_RETRY_MS;
  s_rearInit.lastAttemptMs = now - SENSOR_RETRY_MS;
  s_imuInit.lastAttemptMs = now - SENSOR_RETRY_MS;

  tryInitFront(now);
  tryInitSingle(s_flInit, s_frontLeft, SectorId::FRONT_LEFT, now);
  tryInitSingle(s_frInit, s_frontRight, SectorId::FRONT_RIGHT, now);
  tryInitSingle(s_rearInit, s_rear, SectorId::REAR, now);
  tryInitImu(now);

  // Ultrasonic sensors have no ID register; presence cannot be proven.
  s_fusion.setOnline(SectorId::LEFT, true);
  s_fusion.setOnline(SectorId::RIGHT, true);

  s_fusion.updateHealth(now);
  SpatialSnapshot initial;
  s_fusion.buildSnapshot(initial, now);
  s_snapshot = initial;

  Serial.println("[Spatial] sensor layer initialised");
  return true;
}

bool spatialStartTask() {
  if (s_taskStarted) return true;
  if (s_snapshotMutex == nullptr) return false;

  BaseType_t ok = xTaskCreate(sensorTaskLoop,
                              "SensorTask",
                              SENSOR_TASK_STACK_BYTES,
                              nullptr,
                              SENSOR_TASK_PRIORITY,
                              nullptr);
  s_taskStarted = (ok == pdPASS);
  return s_taskStarted;
}

bool spatialGetSnapshot(SpatialSnapshot& out, uint32_t timeoutMs) {
  if (s_snapshotMutex == nullptr) return false;
  if (xSemaphoreTake(s_snapshotMutex, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return false;
  out = s_snapshot;
  const bool ready = s_snapshotReady;
  xSemaphoreGive(s_snapshotMutex);
  return ready;
}

bool spatialReady() {
  return s_snapshotReady;
}

void spatialPrintStatus(const SpatialSnapshot& snapshot) {
  static const char* names[kSectorCount] = {"FRONT", "F-L", "F-R", "LEFT", "RIGHT", "REAR"};

  Serial.printf("[Spatial] t=%lu online=0x%02X valid=0x%02X stale=0x%02X degraded=%d\n",
                static_cast<unsigned long>(snapshot.timestampMs), snapshot.onlineMask,
                snapshot.validMask, snapshot.staleMask, snapshot.degraded ? 1 : 0);

  for (uint8_t i = 0; i < kSectorCount; ++i) {
    const SectorState& s = snapshot.sectors[i];
    if (!s.online) {
      Serial.printf("  %-5s OFFLINE\n", names[i]);
      continue;
    }
    Serial.printf("  %-5s %4u mm zone=%u az=%4d hazard=%d stale=%d\n", names[i],
                  static_cast<unsigned>(s.filteredDistMm), s.zone, s.targetAzimuthDeg,
                  s.isHeadHazard ? 1 : 0, s.stale ? 1 : 0);
  }

  Serial.printf("  IMU pose p=%.1f r=%.1f yaw=%.1f motion=%u var=%.3f %s\n",
                snapshot.imu.pitchDeg, snapshot.imu.rollDeg, snapshot.imu.yawRateDegPerSec,
                static_cast<unsigned>(snapshot.imu.motion), snapshot.imu.accelVariance,
                snapshot.imuOnline ? "" : "(OFFLINE)");
}
