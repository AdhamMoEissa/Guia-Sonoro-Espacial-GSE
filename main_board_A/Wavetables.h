#ifndef WAVETABLES_H
#define WAVETABLES_H

#include <stdint.h>
#include "Audio_Config.h"

#define WAVETABLE_SIZE    256
#define WAVETABLE_OCTAVES 8

// Builds the sine and band-limited saw/square lookup tables (call once at boot).
void initWavetables();

// Returns the 256-sample lookup table for each waveform.
// Saw and square select an octave-band table to avoid aliasing at high pitches.
const int16_t* getSineTable();
const int16_t* getSawTable(uint32_t phaseInc);
const int16_t* getSquareTable(uint32_t phaseInc);

// Converts a frequency in Hz to a 32-bit fixed-point phase increment.
uint32_t freqToPhaseInc(float freqHz);

// Precomputed Q15 exponential decay multiplier for a -60 dB fade over
// durationMs. Table is built once by initWavetables(); the audio task only
// performs a lookup, never a floating-point exp().
uint16_t decayKForMs(uint16_t durationMs);

// Converts an azimuth in degrees (0=front, +90=right, 180=rear, -90/270=left)
// into constant-power Q15 stereo gains for Left and Right.
void azimuthToSpeakerGains(int16_t azimuthDeg, int16_t gains[AUDIO_NUM_CHANNELS]);

#endif // WAVETABLES_H
