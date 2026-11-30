#ifndef AUDIO_ENGINE_H
#define AUDIO_ENGINE_H

#include <stdint.h>
#include "Audio_Config.h"

// Builds wavetables, starts I2S TDM output, and launches the FreeRTOS audio task.
bool audioInit();

// Sets overall output volume (0..100%).
void audioSetMasterVolume(uint8_t percent);

// Plays a synthesized tone at a virtual direction (0=front, 90=right, 180=rear, 270=left).
void audioPlayTone(float freqHz, WaveMix mix, uint16_t durationMs, int16_t azimuthDeg);

// Plays a synthesized tone directly on one speaker (useful for channel testing).
void audioPlayOnSpeaker(float freqHz, WaveMix mix, uint16_t durationMs, SpeakerId speaker);

// Silences all active voices immediately.
void audioStopAll();

// Internal: renders one interleaved 4-channel int16 block (called by Audio_Task).
void audioRenderBlock(int16_t* outInterleaved, int frames);

#endif // AUDIO_ENGINE_H
