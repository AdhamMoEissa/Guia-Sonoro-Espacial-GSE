#ifndef AUDIO_ENGINE_ADAPTER_H
#define AUDIO_ENGINE_ADAPTER_H

// Thin boundary between the sonification engine and the fixed-point synth.
// Keeps mapping/cognition code free of audio internals.

#include <stdint.h>

#include "Audio_Engine.h"
#include "QuadPanner.h"
#include "SpatialTypes.h"
#include "Wavetables.h"

class AudioEngineAdapter {
 public:
  // Converts a high-level VoiceCommand into fixed-point VoiceParams and queues
  // it. Returns false when the queue is full (caller may retry next tick).
  bool triggerVoice(const VoiceCommand& cmd) {
    if (!audioIsReady()) return false;

    VoiceParams p = {};
    p.phaseInc = freqToPhaseInc(cmd.freqHz);
    p.mix = cmd.mix;
    p.attackMs = cmd.attackMs;
    p.decayMs = cmd.decayMs;
    p.expDecay = cmd.expDecay;
    p.priority = (cmd.priority > 2) ? 2 : cmd.priority;

    float gains[AUDIO_NUM_CHANNELS];
    if (cmd.omni) {
      // System cue: equal energy in both stereo drivers (0.7071^2 * 2 == 1.0).
      for (int i = 0; i < AUDIO_NUM_CHANNELS; ++i) gains[i] = 0.7071f;
    } else {
      quadPanGains(static_cast<float>(cmd.azimuthDeg), gains);
    }
    quadScaleGains(gains, cmd.amplitude);

    for (int i = 0; i < AUDIO_NUM_CHANNELS; ++i) {
      int32_t q = static_cast<int32_t>(gains[i] * 32767.0f + 0.5f);
      if (q < 0) q = 0;
      if (q > 32767) q = 32767;
      p.gains[i] = static_cast<int16_t>(q);
    }

    return audioPlayVoice(p);
  }
};

#endif  // AUDIO_ENGINE_ADAPTER_H
