#ifndef SECTOR_MANAGER_H
#define SECTOR_MANAGER_H

// Sensor fusion: turns raw sensor frames into validated, filtered, zone-coded
// sector states. Front 8x8 processing includes tilt-compensated ground/ceiling
// rejection and head-height hazard detection.

#include <Arduino.h>

#include "Config.h"
#include "SpatialTypes.h"

class SectorManager {
 public:
  void begin();

  void setImu(const ImuState& imu);
  void setOnline(SectorId id, bool online);

  // frameReceived = a new frame was processed (even if no target was found).
  void updateSingle(SectorId id,
                    bool frameReceived,
                    bool targetValid,
                    uint16_t distanceMm,
                    uint32_t nowMs);

  void updateFrontGrid(const GridReading& grid, uint32_t nowMs);

  void updateHealth(uint32_t nowMs);
  void noteBusFault();

  void buildSnapshot(SpatialSnapshot& out, uint32_t nowMs) const;

 private:
  void applyFiltered(SectorId id, bool targetValid, uint16_t distanceMm, uint32_t nowMs);

  SectorState _sectors[kSectorCount];
  ImuState _imu;
  uint32_t _busFaults = 0;
};

#endif  // SECTOR_MANAGER_H
