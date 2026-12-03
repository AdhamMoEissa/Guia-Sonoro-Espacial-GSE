#ifndef GSE_QUAD_PANNER_H
#define GSE_QUAD_PANNER_H

// Constant-power panning for four speakers arranged as:
//   FL = -45 deg, FR = +45 deg, RR = +135 deg, RL = -135 deg (225 deg)
// Channel order matches SpeakerId in Audio_Config.h: FL, FR, RL, RR.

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

// Fills out[4] with Q15-style linear gains (0..1) for a target azimuth.
// The two speakers bracketing the angle receive cos/sin weights; the other two
// receive zero. Sum of squares is 1.0 by construction.
inline void quadPanGains(float azimuthDeg, float out[AUDIO_NUM_CHANNELS]) {
  for (int i = 0; i < AUDIO_NUM_CHANNELS; ++i) out[i] = 0.0f;

  // Speaker ring in counter-clockwise order starting at front-left.
  static const uint8_t ring[4] = {SPEAKER_FL, SPEAKER_FR, SPEAKER_RR, SPEAKER_RL};

  const float shifted = quadWrap360(azimuthDeg + 45.0f);
  int quad = static_cast<int>(shifted / 90.0f);
  if (quad < 0) quad = 0;
  if (quad > 3) quad = 3;

  const float local = shifted - static_cast<float>(quad) * 90.0f;
  const float p = local / 90.0f;  // 0..1 across the quadrant
  const float a = cosf(p * static_cast<float>(M_PI) * 0.5f);
  const float b = sinf(p * static_cast<float>(M_PI) * 0.5f);

  const uint8_t lo = ring[quad];
  const uint8_t hi = ring[(quad + 1) & 3];
  out[lo] += a;
  out[hi] += b;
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
