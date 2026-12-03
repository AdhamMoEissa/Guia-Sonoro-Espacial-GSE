#ifndef MULTIZONE_TOF_H
#define MULTIZONE_TOF_H

#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>

#include "SpatialTypes.h"
#include "TCA_Mux.h"

// Sentinel channel value for a direct I2C connection without a multiplexer.
#ifndef NO_MUX_CHANNEL
#define NO_MUX_CHANNEL 255
#endif

// Wrapper for the VL53L5CX 8x8 multizone ToF sensor (direct or behind a
// TCA9548A mux). readGrid() exposes all 64 zones so the fusion layer can do
// ground rejection and azimuth estimation instead of collapsing to one scalar.
class MultizoneToF {
 public:
  explicit MultizoneToF(uint8_t muxChannel = NO_MUX_CHANNEL);

  bool init();
  bool begin();  // compatibility alias

  // Returns true when a fresh frame was copied into 'out'. False means no new
  // frame (or a mux/I2C error), never "no target".
  bool readGrid(GridReading& out);

  bool lastBusOk() const { return _lastBusOk; }
  uint16_t faultCount() const { return _faultCount; }

 private:
  uint8_t _muxChannel;
  SparkFun_VL53L5CX _sensor;
  VL53L5CX_ResultsData _data;
  bool _lastBusOk = true;
  uint16_t _faultCount = 0;
};

#endif  // MULTIZONE_TOF_H
