# SpatialAssist / GSE — 360° Wearable Spatial Audio Navigation

An assistive embedded navigation prototype for visually impaired users. The
wearable device (Node A) fuses optical Time-of-Flight, ultrasonic and inertial
sensing into four-channel spatial audio, and streams live 10 Hz ESP-NOW
telemetry to a handheld ST7735 radar display (Node B).

> **Status:** working firmware for ESP32-C6. This is a research/capstone
> prototype, **not** a certified mobility aid. Read the safety section before
> relying on it.

---

## 1. What is implemented

| Area | State |
| --- | --- |
| ESP32-C6 sensor + audio firmware | Implemented, compiles cleanly |
| 4-channel TDM audio (4x MAX98357A) | Implemented |
| 8x8 ToF with tilt-compensated ground rejection | Implemented |
| 3x single-zone ToF with status/signal validation | Implemented |
| 2x ultrasonic flank sensing | Implemented |
| MPU-6050 complementary filter + motion classification | Implemented |
| Pentatonic zone mapping, habituation, micro-staggering | Implemented |
| Fail-loud sensor health cues | Implemented |
| ESP-NOW telemetry + Serial CLI (`Node A` → `Node B`) | Implemented |
| Handheld ST7735 radar display (`main_board_B`) | Implemented |
| Hardware validation on a full rig | **Required before use** |

The previous README described a larger system than the repository contained.
The sections below describe what the code actually does.

---

## 2. Architecture

```
                    NODE A — wearable (ESP32-C6, single core)
  ┌────────────────────────────────────────────────────────────────────┐
  │ VL53L5CX 8x8 ─┐                                                    │
  │ VL53L1X FL  ──┤ TCA9548A                                           │
  │ VL53L1X FR  ──┤ (ch 0..3)                                          │
  │ VL53L1X REAR─┘        ┌──────────────────────────────────────────┐  │
  │                       │ SensorTask (prio 2, 50 Hz)               │  │
  │ MPU-6050 ────────────►│  read → validate → filter → fuse         │  │
  │ 2x ultrasonic ───────►│  ground/ceiling rejection, head hazard   │  │
  │                       └───────────────┬──────────────────────────┘  │
  │                                       │ SpatialSnapshot (mutex)     │
  │                       ┌───────────────▼──────────────────────────┐  │
  │                       │ SonifyTask (prio 3, 100 Hz)              │  │
  │                       │  zones → pentatonic notes → habituation   │  │
  │                       └───────────────┬──────────────────────────┘  │
  │                                       │ VoiceCommand (lock-free Q)  │
  │                       ┌───────────────▼──────────────────────────┐  │
  │                       │ AudioTask (prio 5)                       │  │
  │                       │  8-voice fixed-point synth → I2S TDM     │  │
  │                       └───────────────┬──────────────────────────┘  │
  │                                       │ BCLK/LRC/DIN                │
  │                             4x MAX98357A → 4 speakers               │
  └────────────────────────────────────────────────────────────────────┘
```

Tasks are **priority scheduled, never core-pinned** (the C6 has one core).
The audio task blocks on I2S DMA, so lower-priority tasks run between blocks.

---

## 3. Sensing and fusion

### Sensors

| Sensor | Quantity | Interface | Rate | Purpose |
| --- | --- | --- | --- | --- |
| ST VL53L5CX | 1 | I2C via mux ch 0 | 15 Hz | Front 8x8 grid, azimuth + head hazard |
| ST VL53L1X | 3 | I2C via mux ch 1–3 | ~16 Hz | Front-left, front-right, rear |
| RCWL-1601 | 2 | GPIO trig/echo | ~16 Hz | Left/right flanks, optically transparent obstacles |
| MPU-6050 | 1 | I2C direct (0x68) | 50 Hz | Pitch/roll, yaw rate, motion state |

The ToF sensors share I2C address `0x29`, so the TCA9548A multiplexer is
mandatory. The IMU is on the main bus at `0x68` and does not need a mux channel.

### Front-grid processing

For every 8x8 cell:

1. Accept only `target_status` 5 or 9 and distance 20–4000 mm.
2. Compute world elevation `phi = pitch + (3.5 - row) * 5.625°`.
3. Reject floor cells when `phi < -10°` and the return is at or beyond
   85 % of the expected flat-floor distance from `HEAD_HEIGHT_MM`.
4. Reject ceiling cells when `phi > +25°` and distance > 1200 mm.
5. Flag a head-height hazard when the vertical offset is −150…+350 mm and the
   target is closer than 1500 mm.
6. Keep the closest surviving cell and derive its azimuth from the column.

Without these steps the floor and the wearer's own body dominate the reading.

### Validation and filtering

- VL53L1X: require status 0, distance within range, minimum signal per SPAD and
  maximum ambient per SPAD. Long-distance mode is enabled (~4 m nominal).
- EMA smoothing: `filtered = (3*new + 2*old) / 5`.
- Zone changes require 50 mm of hysteresis at every boundary.
- A sensor that is online but produces no frame for 500 ms is **stale**.
- A mux NACK is surfaced as a bus fault; I2C recovery is attempted at most once
  per second.

### Motion classification

Complementary filter (`alpha = 0.98`) fuses accelerometer angles with gyro
integration. A 500 ms rolling variance of `|a|` plus a 300 ms debounce
classifies `STATIONARY`, `WALKING`, or `HEAD_SCANNING` (|yaw rate| > 25 °/s).

---

## 4. Sonification

### Distance zones

| Zone | Distance | Note | Base | Head hazard | Pulse interval |
| --- | --- | --- | --- | --- | --- |
| 0 | > 1800 mm | silent | — | — | off |
| 1 | 1400–1800 mm | C4 | 261.63 Hz | ×2 | 1000 ms |
| 2 | 1000–1400 mm | D4 | 293.66 Hz | ×2 | 500 ms |
| 3 | 700–1000 mm | E4 | 329.63 Hz | ×2 | 300 ms |
| 4 | 450–700 mm | G4 | 392.00 Hz | ×2 | 180 ms |
| 5 | < 450 mm | A4 | 440.00 Hz | ×2 | 115 ms |

### Loudness and timbre

- Perceptual loudness: `A(d) = 0.12 + 0.63 * (1 - t)^2`, `t` normalised over
  300–1800 mm.
- Timbre morphs from a soft sine (far) through a saw-rich mid tone to a
  square-rich, short-decay critical tone.
- Position is panned with constant-power weights to the two speakers bracketing
  the azimuth (FL −45°, FR +45°, RR +135°, RL −135°).

### Habituation and timing

- A static obstacle fades after 2 s (`STATIONARY`) or 3 s (`WALKING`).
- It instantly wakes when the distance moves > 50 mm, the user is
  `HEAD_SCANNING`, or the sector enters the critical zone.
- Critical-zone cues never fade below 35 %.
- Simultaneous due cues are sorted by urgency and micro-staggered by 25 ms so
  they remain perceptually distinct.

### Fail-safe cues

A degraded system is **audible**, never silent:

- Two 196 Hz omni-directional pulses every 4 s when a required sensor is
  offline or stale.
- Louder cue when every ranging sector is down.
- The cue starts only after a 3 s boot grace period.

`REQUIRED_SENSOR_MASK` and `REQUIRE_IMU` in `Config.h` control which sensors can
raise a fault. Set them to `0` on a bench without the full harness.

---

## 5. Audio hardware

Four MAX98357A amplifiers share **one** I2S bus in TDM mode. The code drives an
8-slot, 128-BCLK frame with slots 0–3 active; this is what makes the MAX98357A
lock into 16-bit TDM mode.

| Speaker | TDM slot | `SD_MODE` | `GAIN_SLOT` |
| --- | --- | --- | --- |
| Front-left | 0 | Vin | GND |
| Front-right | 1 | Vin | Vin |
| Rear-left | 2 | Vin | Float |
| Rear-right | 3 | Vin | 100 kΩ to Vin |

- Sample rate: 32 kHz, 16-bit.
- 8 voices, fixed-point render, no allocation in the audio path.
- 6 DMA buffers × 128 frames (4 ms each) → 24 ms of buffering.
- Soft-knee limiter prevents hard clipping when cues coincide.
- `audioStopAll()` uses a 6 ms release ramp; voices are stolen by priority and
  then by lowest envelope.

> The older README described “dual I2S”. That is obsolete. Use the single TDM
> bus and the strapping table above.

---

## 6. Bill of materials

### Wearable unit

| Component | Description | Qty |
| --- | --- | --- |
| Microcontroller | **ESP32-C6 DevKit** (single-core RISC-V, Wi-Fi 6) | 1 |
| Multizone ToF | ST **VL53L5CX** 8x8 breakout | 1 |
| Single-zone ToF | ST **VL53L1X** breakout (SparkFun library) | 3 |
| Ultrasonic | **RCWL-1601** or US-016 (3.3 V native) | 2 |
| I2C multiplexer | **TCA9548A** 8-channel | 1 |
| IMU | **MPU-6050** 6-axis module | 1 |
| Audio amplifier | **MAX98357A** mono I2S Class-D | 4 |
| Speakers | 2030 box or 15.4 mm dynamic, 8–32 Ω | 4 |
| Power | 5 V USB power bank, 3000–5000 mAh | 1 |
| Cabling | 28 AWG ribbon / silicone wire | as needed |

---

## 7. Pinout

| ESP32-C6 pin | Function | Connects to |
| --- | --- | --- |
| GPIO 23 | I2C SDA | TCA9548A SDA, MPU-6050 SDA |
| GPIO 22 | I2C SCL | TCA9548A SCL, MPU-6050 SCL |
| GPIO 18 / 19 | Ultrasonic left TRIG / ECHO | Left RCWL-1601 |
| GPIO 20 / 21 | Ultrasonic right TRIG / ECHO | Right RCWL-1601 |
| GPIO 1 | I2S BCLK | All four MAX98357A `BCLK` |
| GPIO 2 | I2S LRC / WS | All four MAX98357A `LRC` |
| GPIO 3 | I2S DIN | All four MAX98357A `DIN` |
| 3V3 / GND | Power | Sensors, mux, IMU, MAX98357A logic |
| 5V / GND | Power | MAX98357A `VIN`, speaker loads |

Sensor wiring matches the physical rig documented in `docs/WIRING.md`.
Avoid GPIO 8/9 (BOOT button / RGB LED), GPIO 12/13 (native USB) and
GPIO 16/17 (UART0 `Serial`) when moving pins.

Mux channels:

| Channel | Device | Address |
| --- | --- | --- |
| 0 | VL53L5CX front 8x8 | 0x29 |
| 1 | VL53L1X front-left | 0x29 |
| 2 | VL53L1X front-right | 0x29 |
| 3 | VL53L1X rear | 0x29 |
| — | MPU-6050 on main bus | 0x68 |

RCWL-1601 ECHO is 3.3 V. If you use a 5 V HC-SR04, add a divider on ECHO.

---

## 8. Repository layout

```
main_board_A/                 # Node A firmware (Arduino sketch)
  main_board_A.ino            # setup + task creation
  Config.h                    # all pins, thresholds, geometry
  SpatialTypes.h              # shared POD structs
  Audio_Config.h              # audio pins, TDM slots, voice limits
  Audio_Engine.*              # fixed-point polyphonic engine
  Audio_Task.*                # priority-5 render/I2S task
  Voice.* / Wavetables.*      # oscillators, envelopes, panning
  I2S_Output.*                # 8-slot TDM init + write + recovery
  AudioEngineAdapter.h        # sonification → synth boundary
  QuadPanner.h                # constant-power 4-speaker panning
  ImuProcessor.*              # MPU-6050 + complementary filter
  Ultrasonic.*                # bounded trigger/echo driver
  Multizone_ToF.*             # VL53L5CX grid
  Single_Zone_ToF.*           # VL53L1X with status/signal checks
  TCA_Mux.h                   # mux select + bus recovery
  SectorManager.*             # filtering, zones, grid rejection
  SonificationEngine.*        # musical mapping + scheduling
  Spatial_Nav.*               # sensor task + snapshot
  Telemetry.*                 # 10 Hz ESP-NOW broadcast + Serial CLI
  TelemetryPacket.h           # Shared binary packet (Node A <-> Node B)
  ZoneMap.h                   # zone mapping with hysteresis

main_board_B/                 # Node B firmware (handheld radar display)
  main_board_B.ino            # ESP-NOW receiver + ST7735 radar UI
  TelemetryPacket.h           # Shared binary packet (byte-identical)

docs/
  WIRING.md                   # sensor rig wiring (bench-validated)
  HARDWARE_TEST.md            # audio wiring + bring-up/debug guide
  FULL_WIRING_DIAGRAM.md      # unified full-circuit schematic + tables
  full_wiring_diagram.svg     # vector wiring diagram

tests/
  vl53l5cx_diag/              # standalone VL53L5CX/mux diagnostic sketch

.github/workflows/build.yml   # CI: compile the firmware
```

---

## 9. Build and flash

### Arduino CLI (recommended)

```bash
arduino-cli core install esp32:esp32@3.3.12
arduino-cli lib install "SparkFun VL53L5CX Arduino Library@1.0.3"
arduino-cli lib install "SparkFun VL53L1X 4m Laser Distance Sensor@1.2.12"
```

The pinned profile uses the Huge APP partition for headroom. The current image
is about 454 KB, so the default partition also fits if you prefer it:

```bash
arduino-cli compile \
  --fqbn "esp32:esp32:esp32c6:PartitionScheme=huge_app" \
  --warnings all main_board_A

arduino-cli upload -p COM5 \
  --fqbn "esp32:esp32:esp32c6:PartitionScheme=huge_app" main_board_A
```

### Arduino IDE

1. Install **esp32 by Espressif** 3.3.x and the two SparkFun libraries above.
2. Board: **ESP32C6 Dev Module**.
3. Partition Scheme: **Huge APP (3MB No OTA/1MB SPIFFS)**.
4. Open `main_board_A/main_board_A.ino` and upload.

### Bring-up order

1. Power the board with audio only. The boot log should report the audio engine.
2. Connect the I2C mux and IMU; the log lists every sensor pass/fail.
3. Connect the four amplifiers and verify slot assignment with the old
   speaker test, or temporarily call `audioPlayOnSpeaker()`.
4. Walk the rig in an empty corridor and tune `HEAD_HEIGHT_MM`, thresholds and
   IMU axis signs.

---

## 10. Tuning and calibration

Everything tunable is in `main_board_A/Config.h`.

| What | Constant |
| --- | --- |
| Speaker/mic geometry | `HEAD_HEIGHT_MM`, `FRONT_DEG_PER_ROW` |
| Hat-brim / glasses mask | `FRONT_MASK_TOP_ROWS`, `FRONT_MASK_*_COLS` |
| IMU mounting rotation | `IMU_PITCH_ACCEL_SIGN`, `IMU_ROLL_ACCEL_SIGN`, gyro signs |
| Distance zones | `ZONE_1_MIN_MM` … `ZONE_4_MIN_MM` |
| Loudness | `SONIFY_AMP_MIN`, `SONIFY_AMP_MAX` |
| Default volume | `AUDIO_DEFAULT_MASTER_VOLUME` |
| Habituation | `SONIFY_HAB_WAIT_*`, `SONIFY_HAB_TAU_MS` |
| Fail-safe policy | `REQUIRED_SENSOR_MASK`, `REQUIRE_IMU` |
| VL53L1X calibration | `VL53L1X_OFFSET_MM`, `VL53L1X_XTALK` |
| VL53L1X temperature refresh | `VL53L1X_TEMP_UPDATE_PERIOD_MS` |
| Sensor retry / stale | `SENSOR_RETRY_MS`, `SENSOR_STALE_MS` |

For VL53L1X offset/crosstalk, place a flat target at a known distance and use
`calibrateOffset()` / `calibrateXTalk()` once, then paste the resulting values
into `Config.h`. The runtime does not auto-calibrate.

---

## 11. CI

`.github/workflows/build.yml` installs the ESP32 core and the two SparkFun
libraries, then compiles `main_board_A` for
`esp32:esp32:esp32c6:PartitionScheme=huge_app` with `--warnings all`.

---

## 12. Safety, failure modes and limitations

This is a prototype. It must not replace a cane, guide dog or professional
orientation training.

**Fail-loud by design**

- Offline or stale required sensor → omni low-tone pair every 4 s.
- All ranging sensors down → louder cue.
- Audio queue overflow, rejected voices and I2S errors are counted.
- A single transient bus fault triggers recovery but does not latch a permanent
  alarm.

**Known limitations**

- **Ultrasonic ambiguity:** a timeout means “clear path” *or* “sensor
  disconnected”. The firmware cannot distinguish them. Treat the flank
  channels as best-effort.
- **No OTA/rollback.** A failed flash requires USB recovery.
- **One core.** Heavy I2C traffic can delay the 50 Hz sensor loop; audio still
  has priority, but sensor latency is not hard real-time.
- **No mechanical calibration model.** Mounting angles and head height are
  assumptions; measure your rig.
- **Not medical-certified.** No redundant power, no watchdog on the audio path,
  no self-test for speaker output.

---

## 13. License

GNU General Public License v3.0. See [`LICENSE`](LICENSE).

The previous README claimed MIT; that was inconsistent with the repository
license and has been corrected.
