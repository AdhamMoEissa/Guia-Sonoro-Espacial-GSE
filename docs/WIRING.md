# Node A — Sensor Wiring (ESP32-C6 + TCA9548A)

Reference wiring for the wearable board: 1x VL53L5CX (8x8), 3x VL53L1X (single zone),
2x RCWL-1601 ultrasonic, behind a TCA9548A I2C mux, on an **ESP32-C6-DevKitC-1**.

Channel map and sensor labels come from `main_board_A/Spatial_Nav.cpp`.
Everything below assumes the DevKitC-1 (J1/J3 headers). If you are on a
XIAO ESP32-C6 instead, see §9 — the default I2C pins are swapped on that board.

---

## 1. Block diagram

```
                    +-------------------------------+
                    |     ESP32-C6-DevKitC-1        |
                    |                               |
   +3V3 rail  <-----| J1-1   3V3                    |
   GND rail   <-----| J1-15  GND                    |
                    |                               |
   SDA  -------> ---| J3-5   GPIO23                 |
   SCL  -------> ---| J3-6   GPIO22                 |
   US-R ECHO <--- ---| J3-7   GPIO21                 |
   US-R TRIG ---> ---| J3-8   GPIO20                 |
   US-L ECHO <--- ---| J3-9   GPIO19                 |
   US-L TRIG ---> ---| J3-10  GPIO18                 |
                    +-------------------------------+
```

All six signal wires land on the same header (J3, physical pins 5–10), so one
6-way ribbon can carry the whole sensor group.

```
  ESP32-C6                        TCA9548A @ 0x70
  GPIO23 (SDA) o------------------o SDA
  GPIO22 (SCL) o------------------o SCL
  3V3          o------------------o VIN
  GND          o------------------o GND
                                  o RST  o--- 3V3
                                  o A0   o--- GND
                                  o A1   o--- GND
                                  o A2   o--- GND
                                  +--+-----+-----+-----+
                                     |     |     |     |
                                   SD0/  SD1/  SD2/  SD3/
                                   SC0   SC1   SC2   SC3
                                     |     |     |     |
                                  [CH0] [CH1] [CH2] [CH3]
                                 VL53L5CX VL53L1X VL53L1X VL53L1X
                                 FRONT 8x8  F-LEFT  F-RIGHT  REAR
                                 @0x29      @0x29   @0x29    @0x29
```

Key idea: **every ToF sensor keeps its factory address `0x29`.** The mux isolates them,
so no XSHUT address-reassignment dance is needed — only the channel select byte changes.

---

## 2. Pin map (ESP32-C6-DevKitC-1)

| Signal | GPIO | Header pin | Code / notes |
| :--- | :---: | :---: | :--- |
| `I2C_SDA` | 23 | J3-5 | Core default SDA for C6. Change `Wire.begin(21, 22)` → `Wire.begin(23, 22)`. |
| `I2C_SCL` | 22 | J3-6 | Core default SCL for C6. Unchanged. |
| `US_RIGHT_ECHO` | 21 | J3-7 | Input. |
| `US_RIGHT_TRIG` | 20 | J3-8 | Output. |
| `US_LEFT_ECHO` | 19 | J3-9 | Input. |
| `US_LEFT_TRIG` | 18 | J3-10 | Output. |
| `3V3` | — | J1-1 | Sensor + mux supply. |
| `GND` | — | J1-15 / J3-1 / J3-12 | Common ground. |

Why these pins: GPIO0–3, 6, 7, 10, 11 and 18–23 are the plain I/O on a C6.
This map avoids every special pin: strapping (4, 5, 8, 9, 15), native USB
(12, 13), UART0/Serial (16, 17), in-module flash (24–30), and the RGB LED on 8.

Do **not** carry the WROOM map over. GPIO5 was fine on an ESP32 but is a C6
strapping pin (MTDI); GPIO9 is the BOOT button; GPIO16/17 are `Serial`.

If you would rather not touch the I2C line in the code, keep `SDA = GPIO21` and move
US-RIGHT ECHO to GPIO23 — but then any library that calls a bare `Wire.begin()` will
silently re-pin the bus to 23/22 and your sensors will stop responding.

---

## 3. Channel assignment

| Mux channel | Sensor | Role | Address | Code reference |
| :---: | :--- | :--- | :---: | :--- |
| 0 | VL53L5CX | Front 8x8 matrix | `0x29` | `MUX_CH_FRONT_MZ` |
| 1 | VL53L1X | Front-left diagonal | `0x29` | `MUX_CH_FL_SZ` |
| 2 | VL53L1X | Front-right diagonal | `0x29` | `MUX_CH_FR_SZ` |
| 3 | VL53L1X | Rear | `0x29` | `MUX_CH_REAR_SZ` |
| 4–7 | — | Spare (IMU could go here) | — | — |

---

## 4. Module pinouts

### VL53L5CX breakout (CH0)

| Module pin | Connect to |
| :--- | :--- |
| `3V3` / `VIN` | `3V3` |
| `GND` | `GND` |
| `SDA` | `SD0` |
| `SCL` | `SC0` |
| `INT` | Not connected (polled) |
| `LP` / `XSHUT` | `3V3` |

### VL53L1X breakouts (CH1–CH3)

| Module pin | Connect to |
| :--- | :--- |
| `VIN` | `3V3` |
| `GND` | `GND` |
| `SDA` | `SDn` |
| `SCL` | `SCn` |
| `XSHUT` | `3V3` (tie high; only needed for address reassignment) |
| `GPIO1` / `INT` | Not connected (polled) |

### TCA9548A mux

| Pin | Connect to | Notes |
| :--- | :--- | :--- |
| `VIN` | `3V3` | **Not 5V.** Most clones put the bus pull-ups on VIN; 5V would over-drive the VL53L5CX. |
| `GND` | `GND` | Single star ground point. |
| `SDA` / `SCL` | GPIO23 / GPIO22 | 2.2k–10k pull-ups to 3V3 (usually onboard). |
| `RST` | `3V3` | Active-low; floating RST causes random drops. |
| `A0/A1/A2` | `GND` | Address `0x70`, matches `TCA9548A_DEFAULT_ADDR`. |

---

## 5. Ultrasonic sensors

RCWL-1601 is 3.3V-native, so TRIG/ECHO go straight to the C6 (no divider). A 5V HC-SR04
would need a divider on ECHO — C6 pins are **not** 5V tolerant.

| Signal | GPIO |
| :--- | :---: |
| US-LEFT `TRIG` / `ECHO` | 18 / 19 |
| US-RIGHT `TRIG` / `ECHO` | 20 / 21 |
| `VCC` | 3V3 |
| `GND` | GND |

Mounting:
- Keep the horns ≥ 30 cm apart, angled away from each other.
- Fire them **sequentially**, ≥ 60 ms apart; simultaneous pings cross-talk.
- ~2 cm dead zone; below that you get false near-hits.

---

## 6. Power

- Sensor draw ≈ 120–180 mA worst case (VL53L5CX dominates). The DevKitC-1 LDO handles it,
  but keep the mux and sensors off the 5V pin.
- 100 nF + 10 µF at the mux VIN, 100 nF at each sensor.
- If you power the board through the `3V3`/`GND` headers from an external supply, remove
  the J5 jumper first (per Espressif's user guide).
- Keep the mux within ~15 cm of the C6; sensor leads ≤ 30–50 cm at 400 kHz. Longer leads →
  drop `Wire.setClock()` to 100000 while debugging.

---

## 7. Bring-up: scan each mux channel

Expected: `0x70` on the root bus, `0x29` on CH0–CH3 only, nothing on CH4–CH7.
(If an MPU-6050 is fitted, it appears as `0x68` on the root bus.)

```cpp
#include <Wire.h>
#define TCA 0x70
#define SDA_PIN 23
#define SCL_PIN 22

void tca(uint8_t ch) {
  Wire.beginTransmission(TCA);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);           // slow while debugging wiring

  Serial.print("root:");
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
  }
  Serial.println();

  for (uint8_t ch = 0; ch < 8; ch++) {
    tca(ch);
    delay(5);
    Serial.printf("CH%u:", ch);
    for (uint8_t a = 0x08; a < 0x78; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
    }
    Serial.println();
  }
  tca(0x00);  // disable all channels
}

void loop() {}
```

| Observation | Meaning |
| :--- | :--- |
| Nothing on root, not even `0x70` | SDA/SCL swapped, no 3V3, or mux RST low. |
| `0x70` present, one channel empty | Sensor unpowered, XSHUT low, or on the wrong `SDn/SCn` pair. |
| `0x29` on CH4–CH7 | Channel line bridged to another channel. |
| `0x29` on the root bus | A sensor is wired past the mux. |
| Root bus shows `0x29` **and** sensors fail at init | Two sensors share a channel. |

---

## 8. Firmware changes the C6 needs

`main_board_A/main_board_A.ino` currently bypasses the mux and uses WROOM-era pins:

```cpp
MultizoneToF multizoneSensor;                    // NO_MUX_CHANNEL => root bus
SingleZoneToF singleZoneSensor("Single-Zone");   // NO_MUX_CHANNEL => root bus
#define trigPin 2    // -> 18
#define echoPin 3    // -> 19
#define trigPin2 5   // -> 20   (GPIO5 is a C6 strapping pin)
#define echoPin2 6   // -> 21
```

Both ToF sensors on the root bus collide at `0x29`, and `init()` will fail for the second
one — that is an address conflict, not a wiring fault. For mux testing, include
`Spatial_Nav.h` and call `initSpatialSensors()` / `readSpatialSensors()`.

In `Spatial_Nav.cpp`: `Wire.begin(21, 22)` → `Wire.begin(23, 22)`.

Use `pulseIn(echoPin, HIGH, 30000)` so a missing echo cannot stall the loop for a second.

### C6 architecture deltas (not wiring, but they bite)

- **One core.** The README's "Core 0 sensing / Core 1 audio" split does not exist on C6;
  sensing and audio must be time-sliced on a single 160 MHz RISC-V core.
- **One I2S peripheral.** Four *independent* channels are not possible from the C6 alone —
  a single I2S can drive two MAX98357A (L/R). Four-channel spatial audio needs a second
  I2S source or a 4-channel I2S DAC. Worth deciding before you wire the amps.
- **Two USB-C ports.** `Serial` follows UART0 (GPIO16/17, the port marked UART). Use that
  port for the monitor, or enable *USB CDC On Boot* to use the native-USB port.

---

## 9. If you are on something other than a DevKitC-1

The C6 pin numbers are the same, but the board defaults differ:

| Board | Default SDA | Default SCL | Notes |
| :--- | :---: | :---: | :--- |
| ESP32-C6-DevKitC-1 | 23 | 22 | This document. |
| XIAO ESP32-C6 | 22 | 23 | SDA/SCL **swapped** vs DevKitC; no onboard I2C pull-ups, add 4.7k. GPIO15 is the user LED. |
| Generic C6 modules | 23 | 22 | Bare modules may not break out GPIO14; 10/11 only on non-SiP-flash parts. |

Since the pins are passed explicitly to `Wire.begin()`, only the two numbers change.
