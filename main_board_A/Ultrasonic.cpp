#include "Ultrasonic.h"

Ultrasonic::Ultrasonic(uint8_t trigPin, uint8_t echoPin, uint16_t maxRangeMm)
    : _trigPin(trigPin), _echoPin(echoPin), _maxRangeMm(maxRangeMm) {
  // Round trip: us = 2 * mm / 0.343 mm/us, plus 2 ms of slack.
  _timeoutUs = static_cast<uint16_t>((static_cast<uint32_t>(maxRangeMm) * 2UL * 1000UL) / 343UL + 2000UL);
}

void Ultrasonic::begin() {
  pinMode(_trigPin, OUTPUT);
  pinMode(_echoPin, INPUT);
  digitalWrite(_trigPin, LOW);
}

bool Ultrasonic::read(uint16_t& distanceMm) {
  digitalWrite(_trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(_trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(_trigPin, LOW);

  const unsigned long durationUs = pulseIn(_echoPin, HIGH, _timeoutUs);
  if (durationUs == 0) {
    distanceMm = _maxRangeMm;
    return false;
  }

  const uint32_t mm = (durationUs * 343UL) / 2000UL;
  if (mm < US_MIN_RANGE_MM || mm > _maxRangeMm) {
    distanceMm = _maxRangeMm;
    return false;
  }

  distanceMm = static_cast<uint16_t>(mm);
  return true;
}
