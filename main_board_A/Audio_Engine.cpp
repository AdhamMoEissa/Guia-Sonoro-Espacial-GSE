#include "Audio_Engine.h"
#include "Wavetables.h"
#include "Voice.h"
#include "I2S_Output.h"
#include "Audio_Task.h"
#include <math.h>

// Command types sent from loop() to the audio task via a lock-free ring buffer.
enum AudioCmdType : uint8_t {
  CMD_PLAY_VOICE = 0,
  CMD_SET_MASTER_VOL,
  CMD_STOP_ALL
};

struct AudioCommand {
  AudioCmdType type;
  uint32_t phaseInc;
  WaveMix mix;
  uint16_t decayK;
  int16_t gains[AUDIO_NUM_CHANNELS];
  int16_t masterGainQ15;
};

// Single-producer (loop) / single-consumer (audio task) lock-free ring buffer.
static AudioCommand s_cmdQueue[AUDIO_CMD_QUEUE_SIZE];
static volatile uint8_t s_cmdHead = 0;
static volatile uint8_t s_cmdTail = 0;

static Voice s_voices[AUDIO_MAX_VOICES];
static int32_t s_mixBus[AUDIO_BLOCK_FRAMES * AUDIO_NUM_CHANNELS];
static int16_t s_masterGainQ15 = 13107; // Default ~40% volume

// Computes Q15 per-16-sample exponential decay factor for a -60 dB fade over durationMs.
static uint16_t durationToDecayK(uint16_t durationMs) {
  if (durationMs < 20) durationMs = 20;
  float controlSteps = (static_cast<float>(durationMs) * AUDIO_SAMPLE_RATE) / (1000.0f * 16.0f);
  // ln(0.001) ~= -6.9078 -> decays to -60 dB at durationMs.
  float k = expf(-6.9078f / controlSteps);
  int32_t kQ15 = static_cast<int32_t>(k * 32768.0f + 0.5f);
  if (kQ15 < 1) kQ15 = 1;
  if (kQ15 > 32760) kQ15 = 32760; // Always guarantee eventual decay to zero
  return static_cast<uint16_t>(kQ15);
}

static bool pushCommand(const AudioCommand& cmd) {
  uint8_t nextHead = (s_cmdHead + 1) & (AUDIO_CMD_QUEUE_SIZE - 1);
  if (nextHead == s_cmdTail) {
    return false; // Queue full; drop command rather than blocking
  }
  s_cmdQueue[s_cmdHead] = cmd;
  s_cmdHead = nextHead;
  return true;
}

// Picks a free voice, or steals the quietest active voice if all are busy.
static Voice* allocateVoice() {
  Voice* quietest = &s_voices[0];
  int32_t minLevel = 0x7FFFFFFF;

  for (int i = 0; i < AUDIO_MAX_VOICES; ++i) {
    if (!s_voices[i].isActive()) {
      return &s_voices[i];
    }
    int32_t lvl = s_voices[i].currentLevel();
    if (lvl < minLevel) {
      minLevel = lvl;
      quietest = &s_voices[i];
    }
  }
  return quietest;
}

static void processCommands() {
  while (s_cmdTail != s_cmdHead) {
    const AudioCommand& cmd = s_cmdQueue[s_cmdTail];

    switch (cmd.type) {
      case CMD_PLAY_VOICE: {
        Voice* v = allocateVoice();
        v->trigger(cmd.phaseInc, cmd.mix, cmd.decayK, cmd.gains);
        break;
      }
      case CMD_SET_MASTER_VOL:
        s_masterGainQ15 = cmd.masterGainQ15;
        break;
      case CMD_STOP_ALL:
        for (int i = 0; i < AUDIO_MAX_VOICES; ++i) {
          s_voices[i].stop();
        }
        break;
    }

    s_cmdTail = (s_cmdTail + 1) & (AUDIO_CMD_QUEUE_SIZE - 1);
  }
}

bool audioInit() {
  initWavetables();
  if (!i2sOutputInit()) {
    return false;
  }
  return startAudioTask();
}

void audioSetMasterVolume(uint8_t percent) {
  if (percent > 100) percent = 100;
  AudioCommand cmd = {};
  cmd.type = CMD_SET_MASTER_VOL;
  cmd.masterGainQ15 = static_cast<int16_t>((static_cast<int32_t>(percent) * 32767) / 100);
  pushCommand(cmd);
}

void audioPlayTone(float freqHz, WaveMix mix, uint16_t durationMs, int16_t azimuthDeg) {
  AudioCommand cmd = {};
  cmd.type = CMD_PLAY_VOICE;
  cmd.phaseInc = freqToPhaseInc(freqHz);
  cmd.mix = mix;
  cmd.decayK = durationToDecayK(durationMs);
  azimuthToSpeakerGains(azimuthDeg, cmd.gains);
  pushCommand(cmd);
}

void audioPlayOnSpeaker(float freqHz, WaveMix mix, uint16_t durationMs, SpeakerId speaker) {
  AudioCommand cmd = {};
  cmd.type = CMD_PLAY_VOICE;
  cmd.phaseInc = freqToPhaseInc(freqHz);
  cmd.mix = mix;
  cmd.decayK = durationToDecayK(durationMs);
  if (speaker < AUDIO_NUM_CHANNELS) {
    cmd.gains[speaker] = 32767;
  }
  pushCommand(cmd);
}

void audioStopAll() {
  AudioCommand cmd = {};
  cmd.type = CMD_STOP_ALL;
  pushCommand(cmd);
}

void audioRenderBlock(int16_t* outInterleaved, int frames) {
  processCommands();

  const int totalSamples = frames * AUDIO_NUM_CHANNELS;
  for (int i = 0; i < totalSamples; ++i) {
    s_mixBus[i] = 0;
  }

  for (int v = 0; v < AUDIO_MAX_VOICES; ++v) {
    if (s_voices[v].isActive()) {
      s_voices[v].render(s_mixBus, frames);
    }
  }

  // Apply master volume and hard-clamp to int16_t range.
  const int32_t master = s_masterGainQ15;
  for (int i = 0; i < totalSamples; ++i) {
    int32_t s = (s_mixBus[i] * master) >> 15;
    if (s > 32767)       s = 32767;
    else if (s < -32768) s = -32768;
    outInterleaved[i] = static_cast<int16_t>(s);
  }
}
