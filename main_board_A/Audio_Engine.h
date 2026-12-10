#ifndef AUDIO_ENGINE_H
#define AUDIO_ENGINE_H

#include <stdint.h>

#include "Audio_Config.h"

// Parameters for one synth voice. Fixed-point so the audio task never needs
// floating point or dynamic allocation.
struct VoiceParams {
  uint32_t phaseInc = 0;
  WaveMix mix = WAVE_SINE;
  uint16_t attackMs = 2;
  uint16_t decayMs = 200;
  bool expDecay = true;
  uint8_t priority = 1;  // 0 ambient, 1 warning, 2 critical/system
  int16_t gains[AUDIO_NUM_CHANNELS] = {0, 0, 0, 0};
};

// Live counters written by the audio task.
struct AudioMetrics {
  uint32_t renderedBlocks = 0;
  uint32_t droppedCommands = 0;
  uint32_t voiceSteals = 0;
  uint32_t rejectedVoices = 0;
  uint32_t i2sWriteErrors = 0;
  uint32_t cpuLoadPermille = 0;
  uint32_t peakLoadPermille = 0;
  uint8_t activeVoices = 0;
  uint8_t queueHighWater = 0;
};

// Builds wavetables, starts I2S TDM output, and launches the FreeRTOS audio task.
bool audioInit();

// True once the audio path is ready to accept commands.
bool audioIsReady();

// Sets overall output volume (0..100%).
void audioSetMasterVolume(uint8_t percent);

// Returns the last configured master volume (0..100%).
uint8_t audioGetMasterVolume();

// Queues a fully specified voice. Returns false if the queue is full or audio
// is not initialised; callers may retry or count the drop.
bool audioPlayVoice(const VoiceParams& params);

// Plays a synthesized tone at a virtual direction
// (0 = front, 90 = right, 180 = rear, 270 = left).
bool audioPlayTone(float freqHz, WaveMix mix, uint16_t durationMs, int16_t azimuthDeg);

// Plays a synthesized tone directly on one speaker (channel testing).
bool audioPlayOnSpeaker(float freqHz, WaveMix mix, uint16_t durationMs, SpeakerId speaker);

// Hardware bring-up self test:
//   phase 1 - one channel at a time, each with its own pitch
//             (FL 440 Hz, FR 660 Hz, RL 880 Hz, RR 1320 Hz)
//   phase 2 - all four channels at once, one distinct pitch per channel
// What you hear identifies the failure mode:
//   single pitch per speaker      -> TDM works, straps are wrong or swapped
//   every speaker plays one pitch -> both amps are on the same TDM slot
//   every speaker plays a chord   -> the amps are not in TDM mode
void audioSelfTest();

// Begins a click-free release of all active voices.
void audioStopAll();

// Internal: renders one interleaved 4-channel int16 block (called by Audio_Task).
void audioRenderBlock(int16_t* outInterleaved, int frames);

// Metrics snapshot (safe to call from any task).
AudioMetrics audioGetMetrics();

// Internal: called by Audio_Task once per second with measured CPU load.
void audioMetricsSetLoad(uint32_t avgPermille, uint32_t peakPermille);

// Internal: called by Audio_Task when an I2S write fails.
void audioMetricsNoteI2sError();

#endif  // AUDIO_ENGINE_H
