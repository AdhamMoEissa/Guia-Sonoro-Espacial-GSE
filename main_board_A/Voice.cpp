#include "Voice.h"
#include "Wavetables.h"

// Q24 envelope constants.
static constexpr int32_t ENV_ONE         = (1 << 24);
static constexpr int32_t ENV_STOP_THRESH = (1 << 14); // ~-60 dB cutoff
static constexpr int     ATTACK_SAMPLES  = (AUDIO_SAMPLE_RATE / 500); // 2 ms click-free attack

void Voice::trigger(uint32_t phaseInc,
                    WaveMix mix,
                    uint16_t decayK_q15,
                    const int16_t gains[AUDIO_NUM_CHANNELS]) {
  _phase = 0;
  _phaseInc = phaseInc;
  _mix = mix;

  _sineTbl = getSineTable();
  _sawTbl = getSawTable(phaseInc);
  _sqrTbl = getSquareTable(phaseInc);

  _env = 0;
  _attackStep = (ATTACK_SAMPLES > 0) ? (ENV_ONE / ATTACK_SAMPLES) : ENV_ONE;
  _inAttack = true;
  _decayK = decayK_q15;
  _decayTick = 0;

  for (int ch = 0; ch < AUDIO_NUM_CHANNELS; ++ch) {
    _gains[ch] = gains[ch];
  }

  _active = true;
}

void Voice::stop() {
  _active = false;
  _env = 0;
}

void Voice::render(int32_t* mixBus, int frames) {
  if (!_active) return;

  // Cache hot members in local variables for the inner loop.
  uint32_t phase = _phase;
  const uint32_t inc = _phaseInc;
  const int16_t wSine = _mix.sine;
  const int16_t wSaw  = _mix.saw;
  const int16_t wSqr  = _mix.square;
  const int16_t* sineT = _sineTbl;
  const int16_t* sawT  = _sawTbl;
  const int16_t* sqrT  = _sqrTbl;
  const int16_t g0 = _gains[0];
  const int16_t g1 = _gains[1];
  const int16_t g2 = _gains[2];
  const int16_t g3 = _gains[3];

  int32_t env = _env;
  bool inAttack = _inAttack;
  uint8_t tick = _decayTick;

  for (int i = 0; i < frames; ++i) {
    // 1. Update envelope (2 ms linear attack, then exponential decay every 16 samples).
    if (inAttack) {
      env += _attackStep;
      if (env >= ENV_ONE) {
        env = ENV_ONE;
        inAttack = false;
      }
    } else {
      if ((++tick & 0x0F) == 0) {
        // Q24 -> Q15, multiply by Q15 decayK, shift back to Q24.
        env = ((env >> 9) * _decayK) >> 6;
        if (env <= ENV_STOP_THRESH) {
          _active = false;
          _env = 0;
          return;
        }
      }
    }

    // 2. Read and blend active waveforms using top 8 bits of 32-bit phase.
    uint8_t idx = static_cast<uint8_t>(phase >> 24);
    int32_t sample = 0;
    if (wSine) sample += static_cast<int32_t>(sineT[idx]) * wSine;
    if (wSaw)  sample += static_cast<int32_t>(sawT[idx])  * wSaw;
    if (wSqr)  sample += static_cast<int32_t>(sqrT[idx])  * wSqr;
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
  _decayTick = tick;
}
