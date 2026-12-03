#ifndef GSE_ZONE_MAP_H
#define GSE_ZONE_MAP_H

// Distance -> musical zone mapping with hysteresis. Pure integer logic, shared
// by the fusion layer and host-side tests.

#include <stdint.h>

#include "Config.h"

namespace gse {

// Zone 0 = silent/clear, 1 = far ... 5 = critical.
inline uint8_t zoneForDistance(uint16_t distanceMm) {
  if (distanceMm > SONIFY_MAX_DIST_MM) return 0;
  if (distanceMm > ZONE_1_MIN_MM) return 1;
  if (distanceMm > ZONE_2_MIN_MM) return 2;
  if (distanceMm > ZONE_3_MIN_MM) return 3;
  if (distanceMm > ZONE_4_MIN_MM) return 4;
  return 5;
}

// Keeps the current zone until the distance has crossed the boundary by
// SONIFY_ZONE_HYSTERESIS_MM, preventing note flutter at zone edges.
inline uint8_t zoneHysteresis(uint16_t distanceMm, uint8_t currentZone) {
  if (currentZone > 5) currentZone = 0;
  const uint8_t candidate = zoneForDistance(distanceMm);
  if (candidate == currentZone) return candidate;

  if (candidate > currentZone) {
    // Moving closer: must pass below the current zone's lower edge by 50 mm.
    const uint16_t boundary = (currentZone == 0)   ? SONIFY_MAX_DIST_MM
                              : (currentZone == 1) ? ZONE_1_MIN_MM
                              : (currentZone == 2) ? ZONE_2_MIN_MM
                              : (currentZone == 3) ? ZONE_3_MIN_MM
                                                   : ZONE_4_MIN_MM;
    if (static_cast<uint32_t>(distanceMm) + SONIFY_ZONE_HYSTERESIS_MM > boundary) {
      return currentZone;
    }
  } else {
    // Moving farther: must pass above the current zone's upper edge by 50 mm.
    const uint16_t boundary = (currentZone == 1)   ? SONIFY_MAX_DIST_MM
                              : (currentZone == 2) ? ZONE_1_MIN_MM
                              : (currentZone == 3) ? ZONE_2_MIN_MM
                              : (currentZone == 4) ? ZONE_3_MIN_MM
                                                   : ZONE_4_MIN_MM;
    if (static_cast<uint32_t>(distanceMm) <=
        static_cast<uint32_t>(boundary) + SONIFY_ZONE_HYSTERESIS_MM) {
      return currentZone;
    }
  }
  return candidate;
}

}  // namespace gse

#endif  // GSE_ZONE_MAP_H
