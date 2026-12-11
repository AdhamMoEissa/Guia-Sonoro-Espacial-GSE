#ifndef GSE_QUAD_PANNER_H
#define GSE_QUAD_PANNER_H

// Constant-power stereo panning for two speakers (Left = -90 deg, Right = +90 deg).
// Channel order matches SpeakerId in Audio_Config.h: LEFT (0), RIGHT (1).

#include <math.h>
#include <stdint.h>

#include "Audio_Config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

inline float quadWrap360(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg < 0.0f) deg += 360.0f;
  return deg;
}

// Fills out[2] with linear gains (0..1) for a target azimuth.
// Maps sin(azimuth) onto [-1, +1] -> p in [0, 1] (-90 deg = full Left,
// 0 / 180 deg = equal center, +90 deg = full Right). L^2 + R^2 == 1.0.
inline void quadPanGains(float azimuthDeg, float out[AUDIO_NUM_CHANNELS]) {
  const float rad = azimuthDeg * static_cast<float>(M_PI) / 180.0f;
  float x = sinf(rad);
  if (x < -1.0f) x = -1.0f;
  if (x > 1.0f) x = 1.0f;

  const float p = 0.5f * (x + 1.0f);  // 0 = full Left, 0.5 = center, 1 = full Right
  out[SPEAKER_LEFT] = cosf(p * static_cast<float>(M_PI) * 0.5f);
  out[SPEAKER_RIGHT] = sinf(p * static_cast<float>(M_PI) * 0.5f);
}

// Applies a scalar amplitude to precomputed pan gains.
inline void quadScaleGains(float gains[AUDIO_NUM_CHANNELS], float amplitude) {
  if (amplitude < 0.0f) amplitude = 0.0f;
  if (amplitude > 1.0f) amplitude = 1.0f;
  for (int i = 0; i < AUDIO_NUM_CHANNELS; ++i) {
    gains[i] *= amplitude;
  }
}

#endif  // GSE_QUAD_PANNER_H
