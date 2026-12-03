#ifndef ULTRASONIC_H
#define ULTRASONIC_H

// Simple trigger/echo ultrasonic driver (RCWL-1601 / US-016 / HC-SR04 with a
// 3.3 V divider). read() is bounded by a timeout so it cannot stall the sensor
// task for long.

#include <Arduino.h>

#include "Config.h"

class Ultrasonic {
 public:
  Ultrasonic(uint8_t trigPin, uint8_t echoPin, uint16_t maxRangeMm = US_MAX_RANGE_MM);

  void begin();

  // Returns true when an echo was measured (distance written in mm).
  // Returns false on timeout: the path is clear OR the sensor is disconnected.
  bool read(uint16_t& distanceMm);

 private:
  uint8_t _trigPin;
  uint8_t _echoPin;
  uint16_t _maxRangeMm;
  uint16_t _timeoutUs;
};

#endif  // ULTRASONIC_H
