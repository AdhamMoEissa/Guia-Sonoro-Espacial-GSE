#include "Multizone_ToF.h"

#ifndef VL53L5CX_RESOLUTION_8X8
#define VL53L5CX_RESOLUTION_8X8 64
#endif

MultizoneToF::MultizoneToF(uint8_t muxChannel) : _muxChannel(muxChannel) {}

bool MultizoneToF::init() {
  if (_muxChannel <= 7) {
    _lastBusOk = selectTCAChannel(_muxChannel);
    if (!_lastBusOk) {
      ++_faultCount;
      return false;
    }
  }

  if (!_sensor.begin()) return false;
  if (!_sensor.setResolution(VL53L5CX_RESOLUTION_8X8)) return false;
  if (!_sensor.setRangingFrequency(15)) return false;  // 15 Hz at 8x8
  if (!_sensor.startRanging()) return false;
  return true;
}

bool MultizoneToF::begin() {
  return init();
}

bool MultizoneToF::readGrid(GridReading& out) {
  if (_muxChannel <= 7) {
    _lastBusOk = selectTCAChannel(_muxChannel);
    if (!_lastBusOk) {
      ++_faultCount;
      return false;
    }
  }

  if (!_sensor.isDataReady()) {
    return false;
  }
  if (!_sensor.getRangingData(&_data)) {
    ++_faultCount;
    return false;
  }

  for (uint8_t i = 0; i < (FRONT_GRID_ROWS * FRONT_GRID_COLS); ++i) {
    out.distanceMm[i] = static_cast<uint16_t>(_data.distance_mm[i]);
    out.targetStatus[i] = _data.target_status[i];
    out.nbTargets[i] = _data.nb_target_detected[i];
  }
  out.timestampMs = millis();
  out.frameValid = true;
  return true;
}
