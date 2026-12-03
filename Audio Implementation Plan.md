# **Implementation Plan: IMU-Assisted Quadraphonic Sonification Engine (ESP32-C6)**

## **1\. System Overview & Target Constraints**

* **Target MCU:** ESP32-C6 (single-core RISC-V at $160MHz$). Do **not** pin FreeRTOS tasks to Core 1; use priority-based task scheduling with the audio synthesis/I2S DMA task at the highest priority and sensor/sonification logic at lower priority.  
* **Existing Dependency:** A 4-channel (FL, FR, RL, RR), 8-voice polyphonic audio engine already exists. Each voice accepts frequency, waveform mix (sin, saw, square), envelope (attack, decay, linear/exponential), and per-speaker gains.  
* **Sensor Inputs:**  
  * 1× VL53L5CX ($8\times 8$ front multizone ToF, $\approx 4{5}^{\circ }$ vertical/horizontal FOV)  
  * 3× VL53L1X (single-zone ToF at $-4{5}^{\circ }$ FL, $+4{5}^{\circ }$ FR, $18{0}^{\circ }$ Rear)  
  * 2× Ultrasonic sensors (at $-9{0}^{\circ }$ Left, $+9{0}^{\circ }$ Right)  
  * 1× 6-axis IMU (3-axis accelerometer \+ 3-axis gyroscope, e.g., MPU-6050)

## **2\. File & Module Architecture**

Create the following modular structure so sensor fusion, IMU kinematics, and audio scheduling remain decoupled from the existing synth engine:

Plaintext  
src/  
├── Config.h                  // All tunable thresholds, frequencies, and hardware constants  
├── SpatialTypes.h            // Shared POD structs (ImuState, SectorState, VoiceTrigger)  
├── ImuProcessor.h / .cpp     // Complementary filter, motion state machine, head-tilt math  
├── SectorManager.h / .cpp    // Aggregates 6 sensors, applies ground rejection & hysteresis  
├── SonificationEngine.h/.cpp // Pentatonic mapping, timbre, habituation, micro-staggering  
├── QuadPanner.h              // Constant-power 4-speaker gain calculator  
└── AudioEngineAdapter.h      // Thin interface bridging SonificationEngine to existing synth

## **3\. Core Data Structures (SpatialTypes.h & Config.h)**

Define all parameters as constexpr in Config.h so tuning requires no logic edits.

C++  
enum class SectorId : uint8\_t {  
  FRONT \= 0,       // 0 deg (VL53L5CX)  
  FRONT\_LEFT \= 1,  // \-45 deg (VL53L1X)  
  FRONT\_RIGHT \= 2, // \+45 deg (VL53L1X)  
  LEFT \= 3,        // \-90 deg (Ultrasonic)  
  RIGHT \= 4,       // \+90 deg (Ultrasonic)  
  REAR \= 5,        // 180 deg (VL53L1X)  
  COUNT \= 6  
};

enum class MotionState : uint8\_t {  
  STATIONARY,      // Low accel variance, low gyro rate  
  WALKING,         // Elevated accel variance (locomotion)  
  HEAD\_SCANNING    // High yaw rate (user intentionally looking around)  
};

struct ImuState {  
  float pitchDeg;          // \> 0 looking up, \< 0 looking down  
  float rollDeg;           // \> 0 tilting right, \< 0 tilting left  
  float yawRateDegPerSec;  // Angular velocity around vertical axis  
  float accelVariance;     // Rolling variance of \|a\| over 500 ms  
  MotionState motion;  
  uint32\_t timestampMs;  
};

struct SectorState {  
  SectorId id;  
  float angleDeg;          // Nominal azimuth (-180 to \+180, 0 \= front)  
  uint16\_t rawDistMm;  
  uint16\_t filteredDistMm; // EMA-smoothed distance  
  uint8\_t distanceZone;    // 0 \= deadzone, 1..5 \= C4..A4  
  bool isHeadHazard;       // True if front 8x8 detects obstacle at head height  
  bool valid;  
  uint32\_t lastUpdateMs;  
};

struct VoiceCommand {  
  float freqHz;  
  float sinMix;            // 0.0 \- 1.0  
  float sawMix;            // 0.0 \- 1.0  
  float squareMix;         // 0.0 \- 1.0  
  float attackMs;          // 3.0 \- 5.0 ms  
  float decayMs;           // 45.0 \- 160.0 ms  
  bool expDecay;           // true for exponential  
  float gainFL;  
  float gainFR;  
  float gainRL;  
  float gainRR;  
};

## **4\. Module Specifications**

### **Module A: ImuProcessor (Orientation & Motion Classification)**

**Update Rate:** $50–100Hz$.

> 1. **Startup Calibration:** Average $200$ gyro samples at boot while still to compute zero-rate bias offsets (gxBias, gyBias, gzBias).  
> 2. **Complementary Filter (Pitch & Roll):**

Compute accelerometer angles:

$${\theta }_{acc}=atan2({a}_{x},\sqrt{{a}_{y}^{2}+{a}_{z}^{2}}),{\phi }_{acc}=atan2({a}_{y},{a}_{z})$$

* 

Fuse with gyroscope integration ($\alpha =0.98$):

$${\theta }_{k}=\alpha ({\theta }_{k-1}+{g}_{y}\Delta t)+(1-\alpha ){\theta }_{acc}$$

*   
> 3. **Motion State Classifier:**  
   * Maintain a $500ms$ ring buffer of acceleration magnitude $m=\sqrt{{a}_{x}^{2}+{a}_{y}^{2}+{a}_{z}^{2}}$ (in $g$). Compute variance ${\sigma }_{m}^{2}$.  
   * **Classification Rules (with $300ms$ debounce):**  
     * If \$\\vert{}\\text{yawRate}\\vert{} \> 25^\\circ/\\text{s}\$ $\rightarrow$ HEAD\_SCANNING.  
     * Else if ${\sigma }_{m}^{2}>0.015{g}^{2}$ $\rightarrow$ WALKING.  
     * Else $\rightarrow$ STATIONARY.

### **Module B: SectorManager (Sensor Fusion & Tilt Compensation)**

**Update Rate:** $20–30Hz$ (driven by sensor readiness).

> 1. **VL53L5CX ($8\times 8$) Ground-Plane Rejection & Head-Hazard Detection:**  
   * Assume sensor height ${h}_{head}=1650mm$ (configurable) and vertical FOV $=4{5}^{\circ }$ ($5.62{5}^{\circ }$ per row).  
   * For each cell $(r,c)$ where $r=0$ is top row and $r=7$ is bottom row:  
     * Ignore cells whose ST target status is neither 5 nor 9, or distance $<20mm$ or $>1800mm$.

Compute world elevation angle of row $r$:

$${\phi }_{r}={\theta }_{pitch}+(3.5-r)\times 5.62{5}^{\circ }$$

*   
  * **Ground-Plane Filter:** If ${\phi }_{r}<-1{0}^{\circ }$, estimate expected flat-floor distance:  
    \$\$d\_{\\text{floor}} \= \\frac{h\_{\\text{head}}}{\\sin(\\vert{}\\phi\_r\\vert{})}\$\$  
    If ${d}_{r,c}\geq 0.85\times {d}_{floor}$, discard cell as floor.  
    * **Ceiling Filter:** If ${\phi }_{r}>+2{5}^{\circ }$ and ${d}_{r,c}>1200mm$, discard as ceiling.

**Head-Height Hazard Flag:** Compute vertical offset from eye level:

$$\Delta z={d}_{r,c}\cdot \sin ({\phi }_{r})$$

*   
  Mark isHeadHazard \= true if $\Delta z\in [-150mm,+350mm]$ and ${d}_{r,c}<1500mm$.

Select the minimum remaining valid distance across the grid. Also compute horizontal azimuth from column $c$:

$$angleDeg=(c-3.5)\times 5.62{5}^{\circ }$$

*   
  This lets the front sensor smoothly pan across FL and FR instead of locking strictly to ${0}^{\circ }$.  
> 2. **Smoothing & Hysteresis (All 6 Sectors):**  
   * Apply exponential moving average: ${d}_{filt}=0.6\cdot {d}_{raw}+0.4\cdot {d}_{prev}$.  
   * Assign distanceZone ($0–5$) using a $50mm$ **hysteresis band** on zone boundaries so noisy readings do not bounce between adjacent musical notes.

### **Module C: QuadPanner (4-Speaker Constant-Power Panning)**

Speakers sit at fixed nominal angles: FL ($-4{5}^{\circ }$), FR ($+4{5}^{\circ }$), RR ($+13{5}^{\circ }$), RL ($-13{5}^{\circ }$).

> 1. Normalize target azimuth $\theta$ into $[-18{0}^{\circ },+18{0}^{\circ }]$.  
> 2. Identify the two bracketing speakers spanning a $9{0}^{\circ }$ quadrant and compute normalized position $p\in [0,1]$ between them:  
   * Front quadrant ($-4{5}^{\circ }to+4{5}^{\circ }$): $p=\frac{\theta +45}{90}$, pair \= (FL, FR)  
   * Right quadrant ($+4{5}^{\circ }to+13{5}^{\circ }$): $p=\frac{\theta -45}{90}$, pair \= (FR, RR)  
   * Rear quadrant ($+13{5}^{\circ }to-13{5}^{\circ }$): wrap $\theta$, pair \= (RR, RL)  
   * Left quadrant ($-13{5}^{\circ }to-4{5}^{\circ }$): $p=\frac{\theta +135}{90}$, pair \= (RL, FL)

> Compute constant-power gains:

> $${g}_{1}=\cos \left({p\cdot \frac{\pi }{2}}\right),{g}_{2}=\sin \left({p\cdot \frac{\pi }{2}}\right)$$

> 3.   
>    Set the remaining two speaker gains to 0.0f.

### **Module D: SonificationEngine (Mapping, Habituation & Micro-Staggering)**

**Update Rate:** $100Hz$ ($10ms$ tick) for tight rhythmic timing.

#### **1\. Pitch & Distance Zone Table**

| Zone | Distance Range | Note | Base Freq | Head-Hazard Freq (+1 Oct) | Pulse Interval |
| :---- | :---- | :---- | :---- | :---- | :---- |
| 0 | $>1800mm$ | Silent | — | — | Off |
| 1 | $1400–1800mm$ | ${C}_{4}$ | $261.63Hz$ | $523.25Hz$ | $1000ms$ |
| 2 | $1000–1400mm$ | ${D}_{4}$ | $293.66Hz$ | $587.33Hz$ | $500ms$ |
| 3 | $700–1000mm$ | ${E}_{4}$ | $329.63Hz$ | $659.25Hz$ | $300ms$ |
| 4 | $450–700mm$ | ${G}_{4}$ | $392.00Hz$ | $783.99Hz$ | $180ms$ |
| 5 | $<450mm$ | ${A}_{4}$ | $440.00Hz$ | $880.00Hz$ | $115ms$ |

#### **2\. Perceptual Volume Curve**

Clamp $d$ to $[{d}_{\min\limits_{}}=300,{d}_{\max\limits_{}}=1800]$:

$$A(d)={A}_{\min\limits_{}}+({A}_{\max\limits_{}}-{A}_{\min\limits_{}})\cdot {\left({1-\frac{d-{d}_{\min\limits_{}}}{{d}_{\max\limits_{}}-{d}_{\min\limits_{}}}}\right)}^{2}$$

Default ${A}_{\min\limits_{}}=0.12$, ${A}_{\max\limits_{}}=0.75$ (leaving headroom for polyphony).

#### **3\. Timbre Interpolation (Sin / Saw / Square \+ Envelope)**

Always enforce attackMs \= 4.0f and expDecay \= true. Linearly interpolate between these three anchor presets based on distance:

* **Far ($1400–1800mm$):** sin=0.85, saw=0.15, square=0.00, decay=160 ms  
* **Mid ($450–1000mm$):** sin=0.60, saw=0.35, square=0.05, decay=90 ms  
* **Critical ($<450mm$):** sin=0.35, saw=0.40, square=0.25, decay=45 ms

#### **4\. IMU-Aware Habituation State Machine (Per Sector)**

Track anchorDistMm, staticDurationMs, and habituationGain ($1.0\rightarrow 0.0$) for each sector:

* **Wake Condition (Immediate Reset):** Reset staticDurationMs \= 0 and habituationGain \= 1.0f if ANY of the following occur:  
  1. \$\\vert{}d\_{\\text{current}} \- \\text{anchorDistMm}\\vert{} \> 50\\text{ mm}\$ (obstacle moved or user approached).  
  2. imu.motion \== HEAD\_SCANNING (user intentionally turned head to inspect surroundings).  
  3. Sector enters Critical Zone ($<450mm$) — critical hazards **never** habituate to zero; floor habituationGain at 0.35f.  
* **Fade Condition:**  
  * Wait threshold: ${T}_{wait}=2000ms$ if imu.motion \== STATIONARY, else $3000ms$.  
  * Once staticDurationMs \> T\_wait, decay habituationGain by multiplying by $0.5$ every $2000ms$ (continuous exponential decay: habituationGain \*= expf(-dt / 2885.0f)).  
  * Mute sector when habituationGain \< 0.05f.

#### **5\. Asynchronous Pulse Scheduler & Micro-Staggering**

* Each sector maintains nextTriggerMs.  
* On each $10ms$ tick, check all active sectors where now \>= nextTriggerMs and habituationGain \>= 0.05f.  
* Sort due sectors by urgency (closest distance first).  
* Maintain a global lastGlobalTriggerMs:  
  * If now \- lastGlobalTriggerMs \< 15 ms, defer the current sector's trigger by setting nextTriggerMs \= lastGlobalTriggerMs \+ 25 ms (micro-staggering).  
  * Otherwise, build a VoiceCommand, multiply speaker gains by A(d) \* habituationGain, dispatch to AudioEngineAdapter::triggerVoice(cmd), update lastGlobalTriggerMs \= now, and schedule nextTriggerMs \= now \+ pulseIntervalMs.

## **5\. Audio Engine Adapter (AudioEngineAdapter.h)**

Provide a clean boundary so the coding agent plugs into your existing synth without modifying its DSP core:

C++  
class AudioEngineAdapter {  
public:  
  // Maps VoiceCommand to one of the 8 available voices in the existing synth.  
  // Voice stealing policy: if all 8 voices are active, steal the voice with  
  // the lowest remaining envelope amplitude (never steal a Critical Zone voice  
  // unless all 8 are Critical).  
  virtual void triggerVoice(const VoiceCommand& cmd) \= 0;

  // Optional: apply soft-clipping tanh(x) or master gain scaling in mixer  
  // so 4+ simultaneous voices never clip the I2S DAC.  
};

## **6\. Concurrency & Task Layout (ESP32-C6)**

| Task / Context | Priority | Rate | Responsibility |
| :---- | :---- | :---- | :---- |
| **Audio I2S DMA / Synth** (Existing) | Highest (e.g., 5\) | Audio block rate | Renders 8 voices into 4-channel I2S buffers |
| **Sonification Task** | High (3) | $100Hz$ ($10ms$) | Runs SonificationEngine::update(), dispatches VoiceCommand via lock-free FreeRTOS queue |
| **Sensor \+ IMU Task** | Medium (2) | IMU $50Hz$, ToF/US $20Hz$ | Reads I2C/GPIO sensors, updates ImuState and SectorState\[6\] behind a lightweight mutex |
| **Telemetry / Serial Task** | Low (1) | $10Hz$ | Sends ESP-NOW packets to handheld display & prints debug logs |

## **7\. Phased Build Order & Verification Tests for the Coding Agent**

Instruct the coding agent to implement and verify one phase at a time:

> 1. **Phase 1 — Core Types, Config & Panning (Config.h, SpatialTypes.h, QuadPanner.h)**  
   * *Test:* Verify QuadPanner outputs ${g}_{FL}^{2}+{g}_{FR}^{2}+{g}_{RL}^{2}+{g}_{RR}^{2}\approx 1.0$ across $-18{0}^{\circ }$ to $+18{0}^{\circ }$ in $1{5}^{\circ }$ increments.  
> 2. **Phase 2 — IMU Processor (ImuProcessor)**  
   * *Test:* Stream pitchDeg, yawRateDegPerSec, and motion over Serial. Verify tilting head down $3{0}^{\circ }$ reads $\approx -3{0}^{\circ }$, sitting still settles to STATIONARY, walking triggers WALKING, and turning head triggers HEAD\_SCANNING.  
> 3. **Phase 3 — Sector Manager (SectorManager)**  
   * *Test:* Feed mock $8\times 8$ matrices (with simulated floor returns at ${\theta }_{pitch}=-2{5}^{\circ }$) and verify floor cells are rejected while a head-height obstacle at $1000mm$ sets isHeadHazard \= true. Verify $50mm$ hysteresis prevents zone oscillation.  
> 4. **Phase 4 — Sonification Engine (SonificationEngine)**  
   * *Test:* Run a headless Serial simulation with synthetic sector distances:  
     * Confirm two simultaneous obstacles trigger $25ms$ apart (micro-staggering).  
     * Confirm a static obstacle at $1000mm$ fades out after $2s$ (STATIONARY) or $3s$ (WALKING), and immediately wakes up when HEAD\_SCANNING is injected.  
> 5. **Phase 5 — Hardware Integration (AudioEngineAdapter)**  
   * *Test:* Connect AudioEngineAdapter to the existing ESP32-C6 synth, walk through a hallway with a doorway and a low hanging obstacle, and tune A\_min, A\_max, and h\_head in Config.h.