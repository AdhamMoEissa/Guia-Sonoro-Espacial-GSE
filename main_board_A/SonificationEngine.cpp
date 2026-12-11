#include "SonificationEngine.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

#include "Spatial_Nav.h"

// ----------------------------------------------------------------------------
// Tuning tables
// ----------------------------------------------------------------------------
struct ToneAnchor {
  uint16_t distanceMm;
  float sine;
  float saw;
  float square;
  uint16_t decayMs;
};

// Far -> mid -> critical timbre morph anchors.
static constexpr ToneAnchor kFarAnchor = {1600, 0.85f, 0.15f, 0.00f, 160};
static constexpr ToneAnchor kMidAnchor = {725, 0.60f, 0.35f, 0.05f, 90};
static constexpr ToneAnchor kCritAnchor = {300, 0.35f, 0.40f, 0.25f, 45};

static inline float lerpF(float a, float b, float t) { return a + (b - a) * t; }

int16_t SonificationEngine::mixToQ15(float value) {
  if (value <= 0.0f) return 0;
  if (value >= 1.0f) return 32767;
  return static_cast<int16_t>(value * 32767.0f + 0.5f);
}

float SonificationEngine::noteForZone(uint8_t zone) {
  switch (zone) {
    case 1: return 261.63f;  // C4
    case 2: return 293.66f;  // D4
    case 3: return 329.63f;  // E4
    case 4: return 392.00f;  // G4
    case 5: return 440.00f;  // A4
    default: return 0.0f;
  }
}

uint16_t SonificationEngine::pulseIntervalForZone(uint8_t zone) {
  switch (zone) {
    case 1: return 1000;
    case 2: return 500;
    case 3: return 300;
    case 4: return 180;
    case 5: return 115;
    default: return 1000;
  }
}

float SonificationEngine::amplitudeForDistance(uint16_t distanceMm) {
  float d = static_cast<float>(distanceMm);
  if (d < SONIFY_MIN_DIST_MM) d = SONIFY_MIN_DIST_MM;
  if (d > SONIFY_MAX_DIST_MM) d = SONIFY_MAX_DIST_MM;

  const float t = (d - SONIFY_MIN_DIST_MM) / (SONIFY_MAX_DIST_MM - SONIFY_MIN_DIST_MM);
  const float shaped = (1.0f - t) * (1.0f - t);
  return SONIFY_AMP_MIN + (SONIFY_AMP_MAX - SONIFY_AMP_MIN) * shaped;
}

void SonificationEngine::timbreForDistance(uint16_t distanceMm,
                                           float& sine,
                                           float& saw,
                                           float& square,
                                           uint16_t& decayMs) {
  float d = static_cast<float>(distanceMm);
  if (d < static_cast<float>(SONIFY_MIN_DIST_MM)) d = static_cast<float>(SONIFY_MIN_DIST_MM);
  if (d > static_cast<float>(SONIFY_MAX_DIST_MM)) d = static_cast<float>(SONIFY_MAX_DIST_MM);

  if (d >= kFarAnchor.distanceMm) {
    sine = kFarAnchor.sine;
    saw = kFarAnchor.saw;
    square = kFarAnchor.square;
    decayMs = kFarAnchor.decayMs;
    return;
  }

  if (d >= kMidAnchor.distanceMm) {
    const float t = (d - kMidAnchor.distanceMm) / (kFarAnchor.distanceMm - kMidAnchor.distanceMm);
    sine = lerpF(kMidAnchor.sine, kFarAnchor.sine, t);
    saw = lerpF(kMidAnchor.saw, kFarAnchor.saw, t);
    square = lerpF(kMidAnchor.square, kFarAnchor.square, t);
    decayMs = static_cast<uint16_t>(lerpF(kMidAnchor.decayMs, kFarAnchor.decayMs, t));
    return;
  }

  const float t = (d - kCritAnchor.distanceMm) / (kMidAnchor.distanceMm - kCritAnchor.distanceMm);
  sine = lerpF(kCritAnchor.sine, kMidAnchor.sine, t);
  saw = lerpF(kCritAnchor.saw, kMidAnchor.saw, t);
  square = lerpF(kCritAnchor.square, kMidAnchor.square, t);
  decayMs = static_cast<uint16_t>(lerpF(kCritAnchor.decayMs, kMidAnchor.decayMs, t));
}

void SonificationEngine::begin(uint32_t nowMs) {
  for (uint8_t i = 0; i < kSectorCount; ++i) {
    _sectors[i] = SectorSonify();
  }
  _lastTickMs = nowMs;
  _lastGlobalTriggerMs = 0;
  _faultCueNextMs = nowMs + FAULT_CUE_PERIOD_MS;
  _faultPulse = 0;
  _started = true;
}

VoiceCommand SonificationEngine::buildObstacleCommand(const SectorState& sector,
                                                      const SectorSonify& state) const {
  VoiceCommand cmd;
  const uint16_t distance = sector.filteredDistMm;

  float sine, saw, square;
  uint16_t decayMs;
  timbreForDistance(distance, sine, saw, square, decayMs);

  cmd.freqHz = noteForZone(sector.zone);
  if (sector.isHeadHazard) cmd.freqHz *= 2.0f;  // +1 octave for head-height threats
  if (sector.id == SectorId::REAR) {
    // Stereo mode: lower rear obstacles by a fourth and soften to pure sine so
    // center-panned rear threats stay audibly distinct from front obstacles.
    cmd.freqHz *= 0.75f;
    cmd.mix = WAVE_SINE;
  } else {
    cmd.mix.sine = mixToQ15(sine);
    cmd.mix.saw = mixToQ15(saw);
    cmd.mix.square = mixToQ15(square);
  }
  cmd.attackMs = SONIFY_ATTACK_MS;
  cmd.decayMs = decayMs;
  cmd.expDecay = true;
  cmd.priority = (sector.zone >= 4) ? 2 : ((sector.zone >= 2) ? 1 : 0);
  cmd.azimuthDeg = sector.targetAzimuthDeg;
  cmd.amplitude = amplitudeForDistance(distance) * state.habituation;
  cmd.omni = false;
  return cmd;
}

void SonificationEngine::update(const SpatialSnapshot& snapshot,
                                uint32_t nowMs,
                                AudioEngineAdapter& adapter) {
  if (!_started) begin(nowMs);

  uint32_t dt = nowMs - _lastTickMs;
  if (dt > 100) dt = 100;
  _lastTickMs = nowMs;

  struct DueEvent {
    uint8_t index;
    uint16_t distanceMm;
  };
  DueEvent due[kSectorCount];
  uint8_t dueCount = 0;

  for (uint8_t i = 0; i < kSectorCount; ++i) {
    const SectorState& sector = snapshot.sectors[i];
    SectorSonify& state = _sectors[i];

    const bool active = sector.online && !sector.stale && sector.targetValid &&
                        sector.zone > 0 && sector.filteredDistMm > 0;

    if (!active) {
      state.habituation = 1.0f;
      state.staticSinceMs = 0;
      state.anchorMm = 0;
      state.nextTriggerMs = 0;
      state.lastZone = 0;
      continue;
    }

    const uint16_t distance = sector.filteredDistMm;

    // Wake conditions: obstacle moved, user is scanning, or the sector just
    // entered the critical zone. Habituation must never hide a fresh hazard.
    const bool moved = (state.anchorMm == 0) ||
                       (abs(static_cast<int>(distance) - static_cast<int>(state.anchorMm)) >
                        SONIFY_HAB_ANCHOR_MM);
    const bool scanning = (snapshot.imu.motion == MotionState::HEAD_SCANNING);
    const bool enteredCritical = (sector.zone == 5) && (state.lastZone != 5);

    if (moved || scanning || enteredCritical) {
      state.anchorMm = distance;
      state.staticSinceMs = nowMs;
      state.habituation = 1.0f;
    } else if (state.staticSinceMs == 0) {
      state.staticSinceMs = nowMs;
    }

    const uint32_t waitMs = (snapshot.imu.motion == MotionState::WALKING)
                                ? SONIFY_HAB_WAIT_WALKING_MS
                                : SONIFY_HAB_WAIT_STATIONARY_MS;

    if ((nowMs - state.staticSinceMs) >= waitMs) {
      state.habituation *= expf(-static_cast<float>(dt) / SONIFY_HAB_TAU_MS);
      const float floorGain =
          (sector.zone == 5) ? SONIFY_HAB_CRITICAL_FLOOR : 0.0f;
      if (state.habituation < floorGain) state.habituation = floorGain;
      if (state.habituation < SONIFY_HAB_MUTE) state.habituation = 0.0f;
    }

    state.lastZone = sector.zone;

    if (state.habituation < SONIFY_HAB_MUTE) continue;

    if (state.nextTriggerMs == 0) state.nextTriggerMs = nowMs;
    if (static_cast<int32_t>(nowMs - state.nextTriggerMs) >= 0) {
      due[dueCount].index = i;
      due[dueCount].distanceMm = distance;
      ++dueCount;
    }
  }

  // Urgency ordering: closest obstacle first.
  for (uint8_t i = 1; i < dueCount; ++i) {
    DueEvent key = due[i];
    int8_t j = static_cast<int8_t>(i - 1);
    while (j >= 0 && due[j].distanceMm > key.distanceMm) {
      due[j + 1] = due[j];
      --j;
    }
    due[j + 1] = key;
  }

  for (uint8_t i = 0; i < dueCount; ++i) {
    const uint8_t idx = due[i].index;
    const SectorState& sector = snapshot.sectors[idx];
    SectorSonify& state = _sectors[idx];

    // Micro-staggering: never fire two voices within SONIFY_MIN_GAP_MS.
    if (_lastGlobalTriggerMs != 0 &&
        (nowMs - _lastGlobalTriggerMs) < SONIFY_MIN_GAP_MS) {
      state.nextTriggerMs = _lastGlobalTriggerMs + SONIFY_MICRO_STAGGER_MS;
      continue;
    }

    VoiceCommand cmd = buildObstacleCommand(sector, state);
    if (adapter.triggerVoice(cmd)) {
      _lastGlobalTriggerMs = nowMs;
      state.nextTriggerMs = nowMs + pulseIntervalForZone(sector.zone);
    } else {
      state.nextTriggerMs = nowMs + 10;  // queue busy; retry next tick
    }
  }

  scheduleFaultCue(snapshot, nowMs, adapter);
}

void SonificationEngine::scheduleFaultCue(const SpatialSnapshot& snapshot,
                                          uint32_t nowMs,
                                          AudioEngineAdapter& adapter) {
  if (!snapshot.degraded) {
    _faultPulse = 0;
    _faultCueNextMs = nowMs + FAULT_CUE_PERIOD_MS;
    return;
  }

  if (nowMs < SENSOR_BOOT_GRACE_MS) return;
  if (static_cast<int32_t>(nowMs - _faultCueNextMs) < 0) return;

  const bool allRangingFailed =
      (snapshot.onlineMask & static_cast<uint8_t>(SENSOR_BIT_OPTICAL)) == 0;

  VoiceCommand cue;
  cue.freqHz = FAULT_CUE_FREQ_HZ;
  cue.mix = WAVE_SINE;
  cue.attackMs = SONIFY_ATTACK_MS;
  cue.decayMs = FAULT_CUE_DURATION_MS;
  cue.expDecay = true;
  cue.priority = 2;
  cue.azimuthDeg = 0;
  cue.amplitude = allRangingFailed ? FAULT_CUE_CRITICAL_AMP : FAULT_CUE_AMP;
  cue.omni = true;  // unambiguous "system" cue, not a direction cue

  if (!adapter.triggerVoice(cue)) {
    _faultCueNextMs = nowMs + 10;  // queue busy; retry next tick
    return;
  }

  ++_faultPulse;
  if (_faultPulse >= FAULT_CUE_PULSES) {
    _faultPulse = 0;
    _faultCueNextMs = nowMs + FAULT_CUE_PERIOD_MS;
  } else {
    _faultCueNextMs = nowMs + FAULT_CUE_DURATION_MS + FAULT_CUE_GAP_MS;
  }
}

// ----------------------------------------------------------------------------
// FreeRTOS task
// ----------------------------------------------------------------------------
static SonificationEngine* s_engine = nullptr;
static AudioEngineAdapter* s_adapter = nullptr;

static void sonificationTaskLoop(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    SpatialSnapshot snapshot;
    if (spatialGetSnapshot(snapshot, 5)) {
      s_engine->update(snapshot, millis(), *s_adapter);
    }
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SONIFY_TICK_MS));
  }
}

bool startSonificationTask(SonificationEngine& engine, AudioEngineAdapter& adapter) {
  s_engine = &engine;
  s_adapter = &adapter;

  BaseType_t ok = xTaskCreate(sonificationTaskLoop,
                              "SonifyTask",
                              SONIFY_TASK_STACK_BYTES,
                              nullptr,
                              SONIFY_TASK_PRIORITY,
                              nullptr);
  return ok == pdPASS;
}
