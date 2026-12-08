#ifndef GSE_TELEMETRY_H
#define GSE_TELEMETRY_H

// Node A low-priority telemetry task (prio 1):
//   - Broadcasts 10 Hz SpatialSnapshot packets over ESP-NOW to Node B
//   - Handles non-blocking Serial CLI commands (h, s, +, -, m, t)

// Initialises Wi-Fi STA + ESP-NOW broadcast peer (when TELEMETRY_ESPNOW_ENABLED).
bool telemetryInit();

// Starts the FreeRTOS TelemetryTask at TELEMETRY_TASK_PRIORITY.
bool telemetryStartTask();

#endif  // GSE_TELEMETRY_H
