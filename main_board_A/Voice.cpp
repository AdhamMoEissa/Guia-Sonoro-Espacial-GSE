#include "Voice.h"

#include "Wavetables.h"

// Q24 envelope constants.
static constexpr int32_t ENV_ONE = (1 << 24);
static constexpr int32_t ENV_STOP_THRESH = (1 << 14);  // ~-60 dB cutoff

static inline int32_t msToSamples(uint16_t ms) {
  int32_t samples = (static_cast<int32_t>(ms) * AUDIO_SAMPLE_RATE) / 1000;
  return samples < 1 ? 1 : samples;
}

void Voice::trigger(uint32_t phaseInc,
                    WaveMix mix,
                    uint16_t attackMs,
                    uint16_t decayMs,
                    bool expDecay,
                    uint8_t priority,
                    const int16_t gains[AUDIO_NUM_CHANNELS]) {
  _phase = 0;
  _phaseInc = phaseInc;

  // Defensive: WaveMix weights are expected to sum to <= 32767. Clamp a bad
  // preset before it can overflow the int32 sample accumulator.
  WaveMix safeMix = mix;
  int32_t weightSum = static_cast<int32_t>(safeMix.sine) + safeMix.saw + safeMix.square;
  if (weightSum > 32767 && weightSum > 0) {
    safeMix.sine = static_cast<int16_t>((static_cast<int32_t>(safeMix.sine) * 32767) / weightSum);
    safeMix.saw = static_cast<int16_t>((static_cast<int32_t>(safeMix.saw) * 32767) / weightSum);
    safeMix.square =
        static_cast<int16_t>((static_cast<int32_t>(safeMix.square) * 32767) / weightSum);
  }
  _mix = safeMix;

  _sineTbl = getSineTable();
  _sawTbl = getSawTable(phaseInc);
  _sqrTbl = getSquareTable(phaseInc);

  if (attackMs < AUDIO_MIN_ATTACK_MS) attackMs = AUDIO_MIN_ATTACK_MS;
  if (attackMs > AUDIO_MAX_ATTACK_MS) attackMs = AUDIO_MAX_ATTACK_MS;

  _env = 0;
  _attackStep = ENV_ONE / msToSamples(attackMs);
  _inAttack = true;
  _releasing = false;

  _expDecay = expDecay;
  _decayK = expDecay ? decayKForMs(decayMs) : 32767;
  _decayStep = expDecay ? 0 : (ENV_ONE / msToSamples(decayMs));
  _decayTick = 0;

  const int32_t releaseSamples = msToSamples(AUDIO_RELEASE_MS);
  _releaseStep = ENV_ONE / releaseSamples;
  if (_releaseStep < 1) _releaseStep = 1;

  _priority = priority;
  for (int ch = 0; ch < AUDIO_NUM_CHANNELS; ++ch) {
    _gains[ch] = gains[ch];
  }

  _active = true;
}

void Voice::release() {
  if (!_active) return;
  _releasing = true;
  _inAttack = false;
}

void Voice::stop() {
  _active = false;
  _env = 0;
  _releasing = false;
}

void Voice::render(int32_t* mixBus, int frames) {
  if (!_active) return;

  // Cache hot members in local variables for the inner loop.
  uint32_t phase = _phase;
  const uint32_t inc = _phaseInc;
  const int16_t wSine = _mix.sine;
  const int16_t wSaw = _mix.saw;
  const int16_t wSqr = _mix.square;
  const int16_t* sineT = _sineTbl;
  const int16_t* sawT = _sawTbl;
  const int16_t* sqrT = _sqrTbl;
  const int16_t g0 = _gains[0];
  const int16_t g1 = _gains[1];
  const int16_t g2 = _gains[2];
  const int16_t g3 = _gains[3];

  int32_t env = _env;
  bool inAttack = _inAttack;
  bool releasing = _releasing;
  uint8_t tick = _decayTick;
  const bool expDecay = _expDecay;
  const int32_t decayStep = _decayStep;
  const int32_t releaseStep = _releaseStep;

  for (int i = 0; i < frames; ++i) {
    // 1. Update envelope.
    if (releasing) {
      env -= releaseStep;
      if (env <= 0) {
        _active = false;
        _env = 0;
        _releasing = false;
        return;
      }
    } else if (inAttack) {
      env += _attackStep;
      if (env >= ENV_ONE) {
        env = ENV_ONE;
        inAttack = false;
      }
    } else if (expDecay) {
      if ((++tick & 0x0F) == 0) {
        // Q24 -> Q15, multiply by Q15 decayK, shift back to Q24.
        env = ((env >> 9) * _decayK) >> 6;
        if (env <= ENV_STOP_THRESH) {
          _active = false;
          _env = 0;
          return;
        }
      }
    } else {
      env -= decayStep;
      if (env <= ENV_STOP_THRESH) {
        _active = false;
        _env = 0;
        return;
      }
    }

    // 2. Read and blend active waveforms using top 8 bits of 32-bit phase.
    uint8_t idx = static_cast<uint8_t>(phase >> 24);
    int32_t sample = 0;
    if (wSine) sample += static_cast<int32_t>(sineT[idx]) * wSine;
    if (wSaw) sample += static_cast<int32_t>(sawT[idx]) * wSaw;
    if (wSqr) sample += static_cast<int32_t>(sqrT[idx]) * wSqr;
    sample >>= 15;

    // 3. Apply envelope (Q24 >> 9 = Q15).
    sample = (sample * (env >> 9)) >> 15;

    // 4. Pan into the 4 speaker channels.
    int32_t* out = &mixBus[i * AUDIO_NUM_CHANNELS];
    if (g0) out[0] += (sample * g0) >> 15;
    if (g1) out[1] += (sample * g1) >> 15;
    if (g2) out[2] += (sample * g2) >> 15;
    if (g3) out[3] += (sample * g3) >> 15;

    phase += inc;
  }

  _phase = phase;
  _env = env;
  _inAttack = inAttack;
  _releasing = releasing;
  _decayTick = tick;
}
