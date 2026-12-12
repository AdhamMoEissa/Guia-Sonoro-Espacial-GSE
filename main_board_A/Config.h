#ifndef GSE_CONFIG_H
#define GSE_CONFIG_H

// ============================================================================
// SpatialAssist / GSE - central configuration
// ----------------------------------------------------------------------------
// Target: ESP32-C6 (single-core RISC-V). Every tunable constant lives here so
// behaviour can be changed without touching control logic.
// ============================================================================

#include <stdint.h>

// ----------------------------------------------------------------------------
// Firmware identity
// ----------------------------------------------------------------------------
#define GSE_FW_VERSION_MAJOR 2
#define GSE_FW_VERSION_MINOR 0
#define GSE_FW_VERSION_PATCH 0

// ----------------------------------------------------------------------------
// I2C bus + TCA9548A multiplexer
// ----------------------------------------------------------------------------
#define PIN_I2C_SDA 23
#define PIN_I2C_SCL 22
#define I2C_CLOCK_HZ 100000
#define I2C_TIMEOUT_MS 25

#define TCA9548A_ADDR 0x70
#define MUX_CH_FRONT 0  // VL53L5CX 8x8
#define MUX_CH_FL 1     // VL53L1X front-left (-45 deg)
#define MUX_CH_FR 2     // VL53L1X front-right (+45 deg)
#define MUX_CH_REAR 3   // VL53L1X rear (180 deg)

// ----------------------------------------------------------------------------
// I2C devices that sit directly on the main bus (not behind the mux)
// ----------------------------------------------------------------------------
#define IMU_I2C_ADDR 0x69  // Grove IMU 9DOF ICM-20600 default (auto-falls back to 0x68)
#define IMU_ENABLED 1

// ----------------------------------------------------------------------------
// Ultrasonic sensors (RCWL-1601 / US-016, 3.3 V native)
// Pins match the physical rig documented in docs/WIRING.md.
// ----------------------------------------------------------------------------
#define PIN_US_LEFT_TRIG 18
#define PIN_US_LEFT_ECHO 19
#define PIN_US_RIGHT_TRIG 20
#define PIN_US_RIGHT_ECHO 21
#define US_MAX_RANGE_MM 2200
#define US_MIN_RANGE_MM 30
#define US_READ_EVERY_N_CYCLES 3  // ~16 Hz at a 20 ms sensor loop

// ----------------------------------------------------------------------------
// Timing / task layout (single core -> priorities, never core pinning)
// ----------------------------------------------------------------------------
#define AUDIO_RENDER_TASK_PRIORITY 5
#define SONIFY_TASK_PRIORITY 3
#define SENSOR_TASK_PRIORITY 2

#define SENSOR_TASK_STACK_BYTES 6144
#define SONIFY_TASK_STACK_BYTES 4096

#define SENSOR_LOOP_PERIOD_MS 20  // 50 Hz loop; IMU sampled every loop
#define SONIFY_TICK_MS 10         // 100 Hz sonification tick

// ----------------------------------------------------------------------------
// Sensor health / fail-safe policy
// ----------------------------------------------------------------------------
#define SENSOR_STALE_MS 500        // no frame for this long -> stale
#define SENSOR_RETRY_MS 2000       // re-attempt a failed init at this rate
#define SENSOR_BOOT_GRACE_MS 3000  // do not scream about faults during boot
#define MUX_RECOVERY_INTERVAL_MS 1000

#define SENSOR_BIT_FRONT (1u << 0)
#define SENSOR_BIT_FL (1u << 1)
#define SENSOR_BIT_FR (1u << 2)
#define SENSOR_BIT_LEFT (1u << 3)
#define SENSOR_BIT_RIGHT (1u << 4)
#define SENSOR_BIT_REAR (1u << 5)
#define SENSOR_BIT_IMU (1u << 6)
#define SENSOR_BIT_ALL 0x7Fu
#define SENSOR_BIT_OPTICAL (SENSOR_BIT_FRONT | SENSOR_BIT_FL | SENSOR_BIT_FR | SENSOR_BIT_REAR)

// Sensors that must be healthy for the device to be considered fully
// operational. Ultrasonic presence cannot be proven (a missing echo looks the
// same as a clear path), so only the four optical ToF sectors are required by
// default. Set to 0 on a bench without the full harness.
#define REQUIRED_SENSOR_MASK (SENSOR_BIT_FRONT | SENSOR_BIT_FL | SENSOR_BIT_FR | SENSOR_BIT_REAR)
// Bench alternative (disable fault cues when sensors are unplugged):
// #define REQUIRED_SENSOR_MASK 0
#define REQUIRE_IMU 0
// Note: a missing IMU can raise a fault cue via REQUIRE_IMU above.

// Enable the I2C mux, ToF/ultrasonic/IMU sensor layer, and sonification task.
// Set to 0 for audio-only bench testing when sensors/mux are not wired.
#define GSE_SENSORS_ENABLED 1

// ----------------------------------------------------------------------------
// Distance zones (mm) and sonification
// ----------------------------------------------------------------------------
#define SONIFY_MAX_DIST_MM 1800
#define SONIFY_MIN_DIST_MM 300
#define SONIFY_ZONE_HYSTERESIS_MM 50

// Zone boundaries. Zone 0 = silent, zone 5 = critical.
#define ZONE_1_MIN_MM 1400
#define ZONE_2_MIN_MM 1000
#define ZONE_3_MIN_MM 700
#define ZONE_4_MIN_MM 450

#define SONIFY_AMP_MIN 0.12f
#define SONIFY_AMP_MAX 0.75f
#define SONIFY_ATTACK_MS 4

#define SONIFY_HAB_WAIT_STATIONARY_MS 2000
#define SONIFY_HAB_WAIT_WALKING_MS 3000
#define SONIFY_HAB_TAU_MS 2885.0f
#define SONIFY_HAB_MUTE 0.05f
#define SONIFY_HAB_CRITICAL_FLOOR 0.35f
#define SONIFY_HAB_ANCHOR_MM 50

#define SONIFY_MIN_GAP_MS 15
#define SONIFY_MICRO_STAGGER_MS 25

// ----------------------------------------------------------------------------
// Degraded-system audible cue (fail loud, never fail silent)
// ----------------------------------------------------------------------------
#define FAULT_CUE_PERIOD_MS 4000
#define FAULT_CUE_FREQ_HZ 196.0f
#define FAULT_CUE_DURATION_MS 110
#define FAULT_CUE_GAP_MS 140
#define FAULT_CUE_PULSES 2
#define FAULT_CUE_AMP 0.30f
#define FAULT_CUE_CRITICAL_AMP 0.45f

// ----------------------------------------------------------------------------
// VL53L1X single-zone tuning
// ----------------------------------------------------------------------------
#define VL53L1X_USE_LONG_MODE 1  // 4 m nominal range vs ~1.3 m in short mode
#define VL53L1X_TIMING_BUDGET_MS 50
#define VL53L1X_INTERMEASUREMENT_MS 60
#define VL53L1X_MIN_SIGNAL_PER_SPAD 1   // reject empty/black returns
#define VL53L1X_MAX_AMBIENT_PER_SPAD 2000  // reject saturated daylight
#define VL53L1X_OFFSET_MM 0    // set after a known-distance calibration
#define VL53L1X_XTALK 0        // set after a window/cover calibration
#define VL53L1X_TEMP_UPDATE_PERIOD_MS 0  // 0 = disabled; e.g. 600000 = 10 min

// ----------------------------------------------------------------------------
// Front 8x8 grid geometry / tilt compensation
// ----------------------------------------------------------------------------
#define FRONT_GRID_ROWS 8
#define FRONT_GRID_COLS 8
#define FRONT_DEG_PER_ROW 5.625f
#define HEAD_HEIGHT_MM 1650
#define FRONT_MIN_VALID_MM 20
#define FRONT_MAX_VALID_MM 4000
#define GROUND_REJECT_BELOW_DEG (-10.0f)
#define CEILING_REJECT_ABOVE_DEG 25.0f
#define HEAD_HAZARD_DZ_MIN_MM (-150)
#define HEAD_HAZARD_DZ_MAX_MM 350
#define HEAD_HAZARD_MAX_MM 1500

// Static margins to mask the wearer's own hat brim / glasses. Counted in grid
// cells from each edge; all zero disables the mask.
#define FRONT_MASK_TOP_ROWS 0
#define FRONT_MASK_BOTTOM_ROWS 0
#define FRONT_MASK_LEFT_COLS 0
#define FRONT_MASK_RIGHT_COLS 0

// ----------------------------------------------------------------------------
// IMU (ICM-20600 / MPU-6050)
// ----------------------------------------------------------------------------
#define IMU_SAMPLE_HZ 50
#define IMU_CALIBRATION_SAMPLES 200
#define IMU_CALIBRATION_SETTLE_MS 300
#define IMU_COMP_ALPHA 0.98f
#define IMU_YAW_SCANNING_DPS 25.0f
#define IMU_WALKING_VARIANCE 0.015f
#define IMU_MOTION_DEBOUNCE_MS 300
#define IMU_VARIANCE_WINDOW_MS 500
#define IMU_ACCEL_LSB_PER_G 16384.0f
#define IMU_GYRO_LSB_PER_DPS 65.5f  // +/-500 dps full scale
#define IMU_GYRO_FS_SEL 1
#define IMU_DLPF_CFG 3  // ~44 Hz accel / 42 Hz gyro

// Axis-sign calibration. Flip these if the board is mounted rotated on the hat.
#define IMU_PITCH_ACCEL_SIGN (-1.0f)  // pitch = atan2(sign * ax, sqrt(ay^2+az^2))
#define IMU_ROLL_ACCEL_SIGN (1.0f)    // roll  = atan2(sign * ay, az)
#define IMU_GYRO_PITCH_SIGN (-1.0f)   // pitch rate contribution from gyro Y
#define IMU_GYRO_ROLL_SIGN (-1.0f)    // roll rate contribution from gyro X

// ----------------------------------------------------------------------------
// Audio
// ----------------------------------------------------------------------------
#define AUDIO_DEFAULT_MASTER_VOLUME 25

// Run the 2-speaker stereo routing self test at boot (phase 1 + phase 2).
// Set to 0 once the hat is wired and verified.
#define GSE_AUDIO_SELF_TEST 0

// ----------------------------------------------------------------------------
// Telemetry (ESP-NOW peer-to-peer link to Node B + Serial CLI)
// Peer MAC addresses (GSE_NODE_A_MAC / GSE_NODE_B_MAC) live in TelemetryPacket.h
// ----------------------------------------------------------------------------
#define TELEMETRY_TASK_PRIORITY 1
#define TELEMETRY_TASK_STACK_BYTES 4096
#define TELEMETRY_PERIOD_MS 100            // 10 Hz ESP-NOW broadcast
#define TELEMETRY_SERIAL_INTERVAL_MS 1000  // 1 Hz status log when enabled
#define TELEMETRY_SERIAL_STATUS_DEFAULT 0  // 0 = quiet; toggle with 's' over Serial
#define TELEMETRY_TOF_ONELINE_DEFAULT 1    // 1 = print all 4 ToFs on 1 line; toggle with 'o'
#define TELEMETRY_TOF_ONELINE_INTERVAL_MS 250  // 4 Hz live ToF readout
#define TELEMETRY_ESPNOW_ENABLED 1
#define TELEMETRY_ESPNOW_CHANNEL 1

// ----------------------------------------------------------------------------
// Tuning helpers
// ----------------------------------------------------------------------------
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#endif  // GSE_CONFIG_H
