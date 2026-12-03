#ifndef SPATIAL_NAV_H
#define SPATIAL_NAV_H

// Public facade for the sensing layer. Owns the I2C bus, the sensor drivers,
// the fusion stage and the 50 Hz sensor FreeRTOS task.

#include <stdint.h>

#include "Config.h"
#include "SpatialTypes.h"

// Initialises Wire, the multiplexer channels, IMU and ultrasonic pins.
// Returns false only for a hard local failure (mutex/task setup).
bool spatialInit();

// Starts the sensor task (priority 2).
bool spatialStartTask();

// Copies the latest fused snapshot. Returns false if no snapshot exists yet.
bool spatialGetSnapshot(SpatialSnapshot& out, uint32_t timeoutMs = 5);

bool spatialReady();

// Human-readable status line, safe to call from a low-priority task.
void spatialPrintStatus(const SpatialSnapshot& snapshot);

#endif  // SPATIAL_NAV_H
