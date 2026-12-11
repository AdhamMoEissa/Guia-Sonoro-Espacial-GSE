#ifndef VOICE_H
#define VOICE_H

#include <stdint.h>

#include "Audio_Config.h"

// Single polyphonic synth voice: wavetable mix, configurable attack,
// exponential or linear decay, click-free release, and 2-speaker stereo panning.
// All rendering is integer-only; no allocation or floating point in render().
class Voice {
 public:
  // Starts (or restarts) the voice with precomputed fixed-point parameters.
  void trigger(uint32_t phaseInc,
               WaveMix mix,
               uint16_t attackMs,
               uint16_t decayMs,
               bool expDecay,
               uint8_t priority,
               const int16_t gains[AUDIO_NUM_CHANNELS]);

  // Begins a short click-free release ramp.
  void release();

  // Stops the voice immediately (used only for a near-silent stolen voice).
  void stop();

  // Renders 'frames' samples and adds them into the interleaved 2-ch int32 bus.
  void render(int32_t* mixBus, int frames);

  bool isActive() const { return _active; }
  uint8_t priority() const { return _priority; }

  // Current envelope level (used for stealing the quietest voice when full).
  int32_t currentLevel() const { return _active ? _env : 0; }

 private:
  bool _active = false;
  bool _inAttack = false;
  bool _releasing = false;
  bool _expDecay = true;

  uint32_t _phase = 0;
  uint32_t _phaseInc = 0;

  WaveMix _mix = {0, 0, 0};
  const int16_t* _sineTbl = nullptr;
  const int16_t* _sawTbl = nullptr;
  const int16_t* _sqrTbl = nullptr;

  int32_t _env = 0;         // Q24 envelope (0 .. 1<<24)
  int32_t _attackStep = 0;  // Q24 increment per sample during attack
  int32_t _decayStep = 0;   // Q24 decrement per sample for linear decay
  int32_t _releaseStep = 0;
  uint16_t _decayK = 32767;  // Q15 exponential multiplier every 16 samples
  uint8_t _decayTick = 0;
  uint8_t _priority = 1;

  int16_t _gains[AUDIO_NUM_CHANNELS] = {0, 0};  // Q15 speaker gains
};

#endif  // VOICE_H
