#include "Single_Zone_ToF.h"

SingleZoneToF::SingleZoneToF(uint8_t muxChannel, const char* label)
    : _muxChannel(muxChannel), _label(label) {}

SingleZoneToF::SingleZoneToF(const char* label) : _muxChannel(NO_MUX_CHANNEL), _label(label) {}

bool SingleZoneToF::init() {
  if (_muxChannel <= 7) {
    _lastBusOk = selectTCAChannel(_muxChannel);
    if (!_lastBusOk) {
      ++_faultCount;
      return false;
    }
  }

  if (_sensor.begin() != 0) {
    return false;
  }

#if VL53L1X_USE_LONG_MODE
  _sensor.setDistanceModeLong();
#else
  _sensor.setDistanceModeShort();
#endif
  _sensor.setTimingBudgetInMs(VL53L1X_TIMING_BUDGET_MS);
  _sensor.setIntermeasurementPeriod(VL53L1X_INTERMEASUREMENT_MS);

#if VL53L1X_OFFSET_MM != 0
  _sensor.setOffset(VL53L1X_OFFSET_MM);
#endif

#if VL53L1X_XTALK != 0
  _sensor.setXTalk(VL53L1X_XTALK);
#endif

  _sensor.startRanging();

  _lastTempUpdateMs = millis();
  return true;
}

bool SingleZoneToF::begin() {
  return init();
}

SingleZoneResult SingleZoneToF::read(uint16_t& distanceMm) {
  if (_muxChannel <= 7) {
    _lastBusOk = selectTCAChannel(_muxChannel);
    if (!_lastBusOk) {
      ++_faultCount;
      return SingleZoneResult::NO_DATA;
    }
  }

  if (!_sensor.checkForDataReady()) {
    return SingleZoneResult::NO_DATA;
  }

  // Read all result fields before clearing the interrupt.
  const uint16_t rawDistance = _sensor.getDistance();
  const uint8_t status = _sensor.getRangeStatus();
  const uint16_t signalPerSpad = _sensor.getSignalPerSpad();
  const uint16_t ambientPerSpad = _sensor.getAmbientPerSpad();
  _sensor.clearInterrupt();

  distanceMm = rawDistance;

  // Status 0 = valid range. Anything else is a failed/sigma/wrapped return.
  if (status != 0) {
    return SingleZoneResult::INVALID;
  }
  if (rawDistance == 0 || rawDistance > FRONT_MAX_VALID_MM) {
    return SingleZoneResult::INVALID;
  }
  if (signalPerSpad < VL53L1X_MIN_SIGNAL_PER_SPAD) {
    return SingleZoneResult::INVALID;
  }
  if (ambientPerSpad > VL53L1X_MAX_AMBIENT_PER_SPAD) {
    return SingleZoneResult::INVALID;
  }

#if VL53L1X_TEMP_UPDATE_PERIOD_MS > 0
  const uint32_t now = millis();
  if (now - _lastTempUpdateMs >= VL53L1X_TEMP_UPDATE_PERIOD_MS) {
    _lastTempUpdateMs = now;
    refreshTemperature();
  }
#endif

  return SingleZoneResult::VALID;
}

void SingleZoneToF::refreshTemperature() {
  if (_muxChannel <= 7) {
    if (!selectTCAChannel(_muxChannel)) {
      ++_faultCount;
      return;
    }
  }
  _sensor.startTemperatureUpdate();
  _sensor.startRanging();
}
