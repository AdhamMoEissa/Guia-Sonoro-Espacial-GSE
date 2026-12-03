#include "Wavetables.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Peak amplitude leaves a little headroom inside int16_t.
static constexpr float TABLE_PEAK = 28000.0f;

static int16_t s_sineTable[WAVETABLE_SIZE];
static int16_t s_sawTables[WAVETABLE_OCTAVES][WAVETABLE_SIZE];
static int16_t s_squareTables[WAVETABLE_OCTAVES][WAVETABLE_SIZE];
static uint32_t s_octaveMaxInc[WAVETABLE_OCTAVES];

// Decay multipliers for 0..2000 ms, built at boot so the audio task never
// calls expf() while rendering.
static constexpr uint16_t kDecayTableMaxMs = 2000;
static uint16_t s_decayKTable[kDecayTableMaxMs + 1];

// Normalizes a float buffer to +-TABLE_PEAK and stores it as int16_t.
static void storeNormalized(const float* src, int16_t* dst) {
  float maxAbs = 0.0f;
  for (int i = 0; i < WAVETABLE_SIZE; ++i) {
    float v = fabsf(src[i]);
    if (v > maxAbs) maxAbs = v;
  }
  float scale = (maxAbs > 1e-6f) ? (TABLE_PEAK / maxAbs) : 0.0f;
  for (int i = 0; i < WAVETABLE_SIZE; ++i) {
    dst[i] = static_cast<int16_t>(src[i] * scale);
  }
}

static uint16_t computeDecayK(uint16_t durationMs) {
  if (durationMs < 20) durationMs = 20;
  const float controlSteps =
      (static_cast<float>(durationMs) * AUDIO_SAMPLE_RATE) / (1000.0f * 16.0f);
  // ln(0.001) ~= -6.9078 -> -60 dB after durationMs.
  const float k = expf(-6.9078f / controlSteps);
  int32_t kQ15 = static_cast<int32_t>(k * 32768.0f + 0.5f);
  if (kQ15 < 1) kQ15 = 1;
  if (kQ15 > 32760) kQ15 = 32760;  // guarantee eventual decay to zero
  return static_cast<uint16_t>(kQ15);
}

void initWavetables() {
  // 0. Decay lookup table.
  for (uint16_t ms = 0; ms <= kDecayTableMaxMs; ++ms) {
    s_decayKTable[ms] = computeDecayK(ms);
  }

  // 1. Pure sine table.
  for (int i = 0; i < WAVETABLE_SIZE; ++i) {
    float angle = (2.0f * static_cast<float>(M_PI) * i) / WAVETABLE_SIZE;
    s_sineTable[i] = static_cast<int16_t>(sinf(angle) * TABLE_PEAK);
  }

  // 2. Band-limited saw and square tables per octave.
  // Octave 0 covers up to ~125 Hz, octave 1 up to ~250 Hz, ..., octave 7 up to Nyquist.
  const float nyquist = AUDIO_SAMPLE_RATE * 0.45f; // Guard band below Nyquist
  float topFreq = 125.0f;
  float bufSaw[WAVETABLE_SIZE];
  float bufSqr[WAVETABLE_SIZE];

  for (int oct = 0; oct < WAVETABLE_OCTAVES; ++oct) {
    s_octaveMaxInc[oct] = freqToPhaseInc(topFreq);

    int maxHarmonic = static_cast<int>(nyquist / topFreq);
    if (maxHarmonic < 1) maxHarmonic = 1;
    if (maxHarmonic > 64) maxHarmonic = 64;

    for (int i = 0; i < WAVETABLE_SIZE; ++i) {
      float phase = (2.0f * static_cast<float>(M_PI) * i) / WAVETABLE_SIZE;
      float sawSum = 0.0f;
      float sqrSum = 0.0f;

      for (int h = 1; h <= maxHarmonic; ++h) {
        // Lanczos sigma factor reduces Gibbs ringing on sharp edges.
        float x = (static_cast<float>(M_PI) * h) / (maxHarmonic + 1);
        float sigma = sinf(x) / x;
        float term = (sinf(phase * h) / h) * sigma;
        sawSum += term;
        if (h & 1) {
          sqrSum += term;
        }
      }

      bufSaw[i] = sawSum;
      bufSqr[i] = sqrSum;
    }

    storeNormalized(bufSaw, s_sawTables[oct]);
    storeNormalized(bufSqr, s_squareTables[oct]);
    topFreq *= 2.0f;
  }
}

const int16_t* getSineTable() {
  return s_sineTable;
}

static int selectOctave(uint32_t phaseInc) {
  for (int oct = 0; oct < WAVETABLE_OCTAVES - 1; ++oct) {
    if (phaseInc <= s_octaveMaxInc[oct]) {
      return oct;
    }
  }
  return WAVETABLE_OCTAVES - 1;
}

const int16_t* getSawTable(uint32_t phaseInc) {
  return s_sawTables[selectOctave(phaseInc)];
}

const int16_t* getSquareTable(uint32_t phaseInc) {
  return s_squareTables[selectOctave(phaseInc)];
}

uint16_t decayKForMs(uint16_t durationMs) {
  if (durationMs > kDecayTableMaxMs) durationMs = kDecayTableMaxMs;
  return s_decayKTable[durationMs];
}

uint32_t freqToPhaseInc(float freqHz) {
  if (freqHz <= 0.0f) return 0;
  // phaseInc = freqHz * 2^32 / AUDIO_SAMPLE_RATE
  double inc = (static_cast<double>(freqHz) * 4294967296.0) / AUDIO_SAMPLE_RATE;
  if (inc >= 2147483648.0) inc = 2147483647.0; // Clamp below Nyquist
  return static_cast<uint32_t>(inc);
}

void azimuthToSpeakerGains(int16_t azimuthDeg, int16_t gains[AUDIO_NUM_CHANNELS]) {
  for (int ch = 0; ch < AUDIO_NUM_CHANNELS; ++ch) {
    gains[ch] = 0;
  }

  // Wrap angle into [0, 359].
  int deg = azimuthDeg % 360;
  if (deg < 0) deg += 360;

  // Speakers sit at 45 (FR), 135 (RR), 225 (RL), 315 (FL).
  // Shift by +45 so each 90-degree quadrant maps cleanly to a speaker pair.
  static const uint8_t ring[4] = {SPEAKER_FL, SPEAKER_FR, SPEAKER_RR, SPEAKER_RL};
  int shifted = (deg + 45) % 360;
  int quad = shifted / 90;         // 0..3
  int localDeg = shifted % 90;     // 0..89 within the quadrant

  // Equal-power pan using the first quadrant of the sine table (indices 0..64).
  int sinIdx = (localDeg * 64) / 90;
  int cosIdx = 64 - sinIdx;

  // Scale TABLE_PEAK (28000) up to Q15 (32767).
  int32_t gA = (static_cast<int32_t>(s_sineTable[cosIdx]) * 32767) / static_cast<int32_t>(TABLE_PEAK);
  int32_t gB = (static_cast<int32_t>(s_sineTable[sinIdx]) * 32767) / static_cast<int32_t>(TABLE_PEAK);
  if (gA > 32767) gA = 32767;
  if (gB > 32767) gB = 32767;

  gains[ring[quad]] = static_cast<int16_t>(gA);
  gains[ring[(quad + 1) & 3]] = static_cast<int16_t>(gB);
}
