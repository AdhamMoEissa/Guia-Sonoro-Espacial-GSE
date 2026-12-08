# Node A — Full Circuit Wiring Diagram

Complete reference schematic and pin-by-pin wiring tables for **Node A** (`main_board_A`), matching [`main_board_A/Config.h`](../main_board_A/Config.h) and [`main_board_A/Audio_Config.h`](../main_board_A/Audio_Config.h).

![Node A Full Circuit Wiring Diagram](full_wiring_diagram.svg)

---

## 1. ESP32-C6-DevKitC-1 Master GPIO Map

| Subsystem | Signal | GPIO | Header Pin | Direction | Connects To |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Power** | `5V` | — | `5V` / USB | In | 5V USB power bank (`>= 2 A`), 4× MAX98357A `VIN` & `SD` |
| **Power** | `3V3` | — | `J1-1` | Out | TCA9548A, 4× ToF sensors, MPU-6050, 2× RCWL-1601 |
| **Power** | `GND` | — | `J1-15` / `J3-1` | Common | Star ground point (power bank, mux, all sensors, all amps) |
| **I2C Main Bus** | `I2C_SDA` | `23` | `J3-5` | Bidir | TCA9548A `SDA` + MPU-6050 `SDA` |
| **I2C Main Bus** | `I2C_SCL` | `22` | `J3-6` | Out | TCA9548A `SCL` + MPU-6050 `SCL` |
| **Ultrasonic Left** | `US_LEFT_TRIG` | `18` | `J3-10` | Out | Left RCWL-1601 `TRIG` |
| **Ultrasonic Left** | `US_LEFT_ECHO` | `19` | `J3-9` | In | Left RCWL-1601 `ECHO` (3.3 V) |
| **Ultrasonic Right** | `US_RIGHT_TRIG` | `20` | `J3-8` | Out | Right RCWL-1601 `TRIG` |
| **Ultrasonic Right** | `US_RIGHT_ECHO` | `21` | `J3-7` | In | Right RCWL-1601 `ECHO` (3.3 V) |
| **I2S TDM Audio** | `AUDIO_PIN_BCLK` | `1` | `J1` | Out | All 4× MAX98357A `BCLK` (in parallel) |
| **I2S TDM Audio** | `AUDIO_PIN_LRC` | `2` | `J1` | Out | All 4× MAX98357A `LRC` (in parallel) |
| **I2S TDM Audio** | `AUDIO_PIN_DOUT` | `3` | `J1` | Out | All 4× MAX98357A `DIN` (in parallel) |

> Avoid `GPIO 8/9` (RGB LED / BOOT), `GPIO 12/13` (native USB), `GPIO 16/17` (UART0 `Serial`), and `GPIO 24–30` (in-module flash).

---

## 2. I2C Bus, TCA9548A Mux, 4× Optical ToF Sensors, and MPU-6050 IMU

### Root I2C Bus (`GPIO 23 SDA`, `GPIO 22 SCL`, `400 kHz`)

| Device | I2C Address | `VIN` / `VCC` | `GND` | `SDA` | `SCL` | Other Pins |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **TCA9548A** (8-Ch Mux) | `0x70` | **`3.3V`** (not 5V!) | `GND` | `GPIO 23` | `GPIO 22` | `RST` → `3.3V`; `A0, A1, A2` → `GND` |
| **MPU-6050** (6-Axis IMU) | `0x68` | `3.3V` | `GND` | `GPIO 23` | `GPIO 22` | `AD0` → `GND`; `INT, XDA, XCL` → NC |

### Downstream Mux Channels (`CH0`–`CH3`, all ToF sensors at factory `0x29`)

| Mux Channel | Sensor | Role | `VIN` / `3V3` | `GND` | `SDA` | `SCL` | `XSHUT` / `LPn` | `INT` / `GPIO1` |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`CH0`** (`MUX_CH_FRONT`) | **VL53L5CX** | Front 8×8 grid | `3.3V` | `GND` | `SD0` | `SC0` | `3.3V` | NC |
| **`CH1`** (`MUX_CH_FL`) | **VL53L1X #1** | Front-Left (`-45°`) | `3.3V` | `GND` | `SD1` | `SC1` | `3.3V` | NC |
| **`CH2`** (`MUX_CH_FR`) | **VL53L1X #2** | Front-Right (`+45°`) | `3.3V` | `GND` | `SD2` | `SC2` | `3.3V` | NC |
| **`CH3`** (`MUX_CH_REAR`) | **VL53L1X #3** | Rear (`180°`) | `3.3V` | `GND` | `SD3` | `SC3` | `3.3V` | NC |
| `CH4`–`CH7` | — | Spare / unused | — | — | — | — | — | — |

---

## 3. Ultrasonic Sensors (2× RCWL-1601, 3.3 V Native)

| Sensor | Role | `VCC` | `GND` | `TRIG` | `ECHO` | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **RCWL-1601 #1** | Left flank | `3.3V` | `GND` | `GPIO 18` | `GPIO 19` | Keep horns `>= 30 cm` apart |
| **RCWL-1601 #2** | Right flank | `3.3V` | `GND` | `GPIO 20` | `GPIO 21` | If substituting 5 V HC-SR04, add resistor divider on `ECHO` |

---

## 4. 4× MAX98357A Amplifiers + 4× Speakers (8-Slot I2S TDM)

All 4 amplifiers share `BCLK` (`GPIO 1`), `LRC` (`GPIO 2`), and `DIN` (`GPIO 3`) in parallel, with `VIN` and `SD` tied to the **5 V rail**. Only the `GAIN` strap differs per channel:

| Amp | Speaker | Azimuth | TDM Slot | `VIN` | `SD` | `GND` | `BCLK` / `LRC` / `DIN` | **`GAIN` Strap** | Speaker Output |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| **AMP 1** | Front-Left (`SPEAKER_FL`) | `-45°` | `0` | `5V` | `5V` | `GND` | `GPIO 1` / `2` / `3` | **`GND`** | `OUT+` / `OUT−` → Speaker 1 |
| **AMP 2** | Front-Right (`SPEAKER_FR`) | `+45°` | `1` | `5V` | `5V` | `GND` | `GPIO 1` / `2` / `3` | **`5V`** (direct wire) | `OUT+` / `OUT−` → Speaker 2 |
| **AMP 3** | Rear-Left (`SPEAKER_RL`) | `-135°` | `2` | `5V` | `5V` | `GND` | `GPIO 1` / `2` / `3` | **Float (NC)** | `OUT+` / `OUT−` → Speaker 3 |
| **AMP 4** | Rear-Right (`SPEAKER_RR`) | `+135°` | `3` | `5V` | `5V` | `GND` | `GPIO 1` / `2` / `3` | **`100 kΩ` resistor to `5V`** | `OUT+` / `OUT−` → Speaker 4 |

---

## 5. Power, Decoupling, and Star Grounding

1. **5 V Rail:** 5 V USB power bank (`>= 2 A`) → ESP32-C6 `5V` and all 4× MAX98357A `VIN`/`SD`. Place a **470–1000 µF electrolytic capacitor** across `5V` and `GND` near the amplifiers to prevent ESP32 brownouts on loud transients.
2. **3.3 V Rail:** ESP32-C6 `3V3` (`J1-1`) → TCA9548A `VIN` (`100 nF + 10 µF` decoupling), 4× ToF sensors (`100 nF` each), MPU-6050, and 2× RCWL-1601. **Never connect the TCA9548A to 5 V.**
3. **Star Ground:** Tie ESP32-C6 `GND`, power bank `GND`, mux `GND`, all sensor `GND`s, and all 4 amp `GND`s to a single star ground point near the power input.

---

## 6. Post-Wiring Checklist

1. Verify `TCA9548A VIN` is at `3.3 V` (not `5 V`) and `RST` is tied to `3.3 V` before powering on.
2. In [`main_board_A/Config.h`](../main_board_A/Config.h), set:
   ```cpp
   #define GSE_SENSORS_ENABLED 1
   ```
   (And optionally set `REQUIRED_SENSOR_MASK` / `REQUIRE_IMU` once all sensors are verified.)
3. Flash `main_board_A` and check the `115200` baud serial monitor for `ready` on `VL53L5CX`, all three `VL53L1X`, and `MPU-6050`.
