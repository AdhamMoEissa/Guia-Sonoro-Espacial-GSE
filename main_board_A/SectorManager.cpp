#include "SectorManager.h"

#include <math.h>

#include "ZoneMap.h"

static constexpr float kDegToRad = 0.017453292519943295f;

void SectorManager::begin() {
  _imu = ImuState();
  _busFaults = 0;

  for (uint8_t i = 0; i < kSectorCount; ++i) {
    SectorState& s = _sectors[i];
    s = SectorState();
    s.id = static_cast<SectorId>(i);
    s.angleDeg = kSectorAngleDeg[i];
    s.targetAzimuthDeg = kSectorAngleDeg[i];
    s.online = false;
    s.frameReceived = false;
    s.targetValid = false;
    s.stale = true;
    s.zone = 0;
  }
}

void SectorManager::setImu(const ImuState& imu) {
  _imu = imu;
}

void SectorManager::setOnline(SectorId id, bool online) {
  const uint8_t idx = sectorIndex(id);
  if (idx >= kSectorCount) return;
  SectorState& s = _sectors[idx];
  if (online && !s.online) {
    s.lastFrameMs = millis();
    s.faultCount = 0;
  }
  s.online = online;
}

void SectorManager::noteBusFault() {
  if (_busFaults < 0xFFFF) ++_busFaults;
}

void SectorManager::applyFiltered(SectorId id,
                                  bool targetValid,
                                  uint16_t distanceMm,
                                  uint32_t nowMs) {
  SectorState& s = _sectors[sectorIndex(id)];

  if (!targetValid) {
    s.targetValid = false;
    s.zone = 0;
    s.isHeadHazard = false;
    return;
  }

  if (s.filteredDistMm == 0) {
    s.filteredDistMm = distanceMm;
  } else {
    // EMA: 0.6 new + 0.4 previous, in integer arithmetic.
    s.filteredDistMm = static_cast<uint16_t>((3u * distanceMm + 2u * s.filteredDistMm) / 5u);
  }

  s.rawDistMm = distanceMm;
  s.targetValid = true;
  s.lastValidMs = nowMs;
  s.zone = gse::zoneHysteresis(s.filteredDistMm, s.zone);
}

void SectorManager::updateSingle(SectorId id,
                                 bool frameReceived,
                                 bool targetValid,
                                 uint16_t distanceMm,
                                 uint32_t nowMs) {
  const uint8_t idx = sectorIndex(id);
  if (idx >= kSectorCount) return;

  SectorState& s = _sectors[idx];
  if (!frameReceived) return;

  s.frameReceived = true;
  s.lastFrameMs = nowMs;
  applyFiltered(id, targetValid, distanceMm, nowMs);
}

void SectorManager::updateFrontGrid(const GridReading& grid, uint32_t nowMs) {
  SectorState& s = _sectors[sectorIndex(SectorId::FRONT)];
  s.frameReceived = true;
  s.lastFrameMs = nowMs;

  const float pitch = _imu.valid ? _imu.pitchDeg : 0.0f;

  uint16_t bestDistance = 0xFFFF;
  uint8_t bestRow = 0;
  uint8_t bestCol = 0;
  bool headHazard = false;

  // Non-const locals avoid -Wtype-limits when a mask is configured as 0.
  uint8_t rowStart = FRONT_MASK_TOP_ROWS;
  uint8_t rowEnd = static_cast<uint8_t>(FRONT_GRID_ROWS - FRONT_MASK_BOTTOM_ROWS);
  uint8_t colStart = FRONT_MASK_LEFT_COLS;
  uint8_t colEnd = static_cast<uint8_t>(FRONT_GRID_COLS - FRONT_MASK_RIGHT_COLS);

  for (uint8_t row = 0; row < FRONT_GRID_ROWS; ++row) {
    if (row < rowStart || row >= rowEnd) {
      continue;  // hat brim / mount shadow
    }
    for (uint8_t col = 0; col < FRONT_GRID_COLS; ++col) {
      if (col < colStart || col >= colEnd) {
        continue;  // glasses / temple arms
      }
      const uint8_t index = static_cast<uint8_t>(row * FRONT_GRID_COLS + col);
      const uint8_t status = grid.targetStatus[index];
      if (status != 5 && status != 9) continue;  // 5 = target, 9 = high confidence

      const uint16_t distance = grid.distanceMm[index];
      if (distance < FRONT_MIN_VALID_MM || distance > FRONT_MAX_VALID_MM) continue;

      // Elevation of this row in world space, compensated for head pitch.
      const float phi = pitch + (3.5f - static_cast<float>(row)) * FRONT_DEG_PER_ROW;

      // Ground-plane rejection: compare against the expected flat-floor range.
      if (phi < GROUND_REJECT_BELOW_DEG) {
        const float sinAbs = fabsf(sinf(phi * kDegToRad));
        if (sinAbs > 0.05f) {
          const float floorDistance = static_cast<float>(HEAD_HEIGHT_MM) / sinAbs;
          if (static_cast<float>(distance) >= 0.85f * floorDistance) {
            continue;
          }
        }
      }

      // Ceiling rejection.
      if (phi > CEILING_REJECT_ABOVE_DEG && distance > 1200) {
        continue;
      }

      // Head-height hazard: vertical offset from eye level.
      const float dz = static_cast<float>(distance) * sinf(phi * kDegToRad);
      if (dz >= HEAD_HAZARD_DZ_MIN_MM && dz <= HEAD_HAZARD_DZ_MAX_MM &&
          distance < HEAD_HAZARD_MAX_MM) {
        headHazard = true;
      }

      if (distance < bestDistance) {
        bestDistance = distance;
        bestRow = row;
        bestCol = col;
      }
    }
  }

  s.isHeadHazard = headHazard;

  if (bestDistance != 0xFFFF) {
    // Horizontal azimuth of the winning cell: columns span roughly +/-22.5 deg.
    s.targetAzimuthDeg = static_cast<int16_t>(
        lroundf((static_cast<float>(bestCol) - 3.5f) * FRONT_DEG_PER_ROW));
    s.rawDistMm = bestDistance;
    applyFiltered(SectorId::FRONT, true, bestDistance, nowMs);
  } else {
    s.targetValid = false;
    s.zone = 0;
  }

  (void)bestRow;
}

void SectorManager::updateHealth(uint32_t nowMs) {
  for (uint8_t i = 0; i < kSectorCount; ++i) {
    SectorState& s = _sectors[i];
    if (s.online) {
      s.stale = (nowMs - s.lastFrameMs) > SENSOR_STALE_MS;
    } else {
      s.stale = true;
    }
  }
}

void SectorManager::buildSnapshot(SpatialSnapshot& out, uint32_t nowMs) const {
  out = SpatialSnapshot();
  out.timestampMs = nowMs;
  out.imu = _imu;
  out.busFaults = static_cast<uint16_t>(_busFaults);

  for (uint8_t i = 0; i < kSectorCount; ++i) {
    out.sectors[i] = _sectors[i];
    if (_sectors[i].online) out.onlineMask |= static_cast<uint8_t>(1u << i);
    if (_sectors[i].targetValid) out.validMask |= static_cast<uint8_t>(1u << i);
    if (_sectors[i].online && _sectors[i].stale) out.staleMask |= static_cast<uint8_t>(1u << i);
  }

  out.imuOnline = _imu.valid;

  const bool requiredMissing =
      (REQUIRED_SENSOR_MASK & ~static_cast<uint32_t>(out.onlineMask)) != 0;
  const bool requiredStale =
      (REQUIRED_SENSOR_MASK & static_cast<uint32_t>(out.staleMask)) != 0;
  const bool imuMissing = (REQUIRE_IMU != 0) && !out.imuOnline;

  out.degraded = requiredMissing || requiredStale || imuMissing;
}
