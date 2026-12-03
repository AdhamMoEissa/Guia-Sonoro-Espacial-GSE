#ifndef SINGLE_ZONE_TOF_H
#define SINGLE_ZONE_TOF_H

#include <Arduino.h>
#include <SparkFun_VL53L1X.h>

#include "Config.h"
#include "TCA_Mux.h"

#ifndef NO_MUX_CHANNEL
#define NO_MUX_CHANNEL 255
#endif

enum class SingleZoneResult : uint8_t {
  NO_DATA = 0,  // sensor has no new frame yet
  VALID = 1,    // trustworthy target distance
  INVALID = 2   // frame received but status/signal rejected it
};

// Wrapper for a VL53L1X single-zone ToF sensor (direct or behind a TCA9548A).
class SingleZoneToF {
 public:
  SingleZoneToF(uint8_t muxChannel, const char* label);
  explicit SingleZoneToF(const char* label);

  bool init();
  bool begin();  // compatibility alias

  // Reads one frame if available. Distance is only meaningful for VALID.
  SingleZoneResult read(uint16_t& distanceMm);

  const char* getLabel() const { return _label; }
  bool lastBusOk() const { return _lastBusOk; }
  uint16_t faultCount() const { return _faultCount; }

  // Recalibrates for temperature drift. Blocks for roughly one measurement and
  // restarts ranging. Call rarely (e.g. every 10 minutes) if enabled.
  void refreshTemperature();

 private:
  uint8_t _muxChannel;
  const char* _label;
  SFEVL53L1X _sensor;
  bool _lastBusOk = true;
  uint16_t _faultCount = 0;
  uint32_t _lastTempUpdateMs = 0;
};

#endif  // SINGLE_ZONE_TOF_H
