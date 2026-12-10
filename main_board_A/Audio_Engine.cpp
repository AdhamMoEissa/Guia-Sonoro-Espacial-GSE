#include "Audio_Engine.h"

#include <Arduino.h>
#include <atomic>
#include <math.h>

#include "Audio_Task.h"
#include "Config.h"
#include "I2S_Output.h"
#include "Voice.h"
#include "Wavetables.h"

// ----------------------------------------------------------------------------
// Command queue (single producer: control tasks / single consumer: audio task)
// ----------------------------------------------------------------------------
enum AudioCmdType : uint8_t {
  CMD_PLAY_VOICE = 0,
  CMD_SET_MASTER_VOL,
  CMD_STOP_ALL
};

struct AudioCommand {
  AudioCmdType type = CMD_STOP_ALL;
  VoiceParams voice;
  int16_t masterGainQ15 = 0;
};

static AudioCommand s_cmdQueue[AUDIO_CMD_QUEUE_SIZE];
static std::atomic<uint8_t> s_cmdHead{0};
static std::atomic<uint8_t> s_cmdTail{0};
static std::atomic<bool> s_audioReady{false};
static portMUX_TYPE s_cmdProdMux = portMUX_INITIALIZER_UNLOCKED;

static Voice s_voices[AUDIO_MAX_VOICES];
static int32_t s_mixBus[AUDIO_BLOCK_FRAMES * AUDIO_NUM_CHANNELS];
static int16_t s_masterGainQ15 = 13107;  // Default ~40% volume
static uint8_t s_masterVolumePercent = AUDIO_DEFAULT_MASTER_VOLUME;

// Soft-knee limiter LUT: index = |sample| >> 5, value = compressed magnitude.
static int16_t s_softClipLut[1024];

static AudioMetrics s_metrics;

static void buildSoftClipLut() {
  const float knee = 0.80f * 32767.0f;
  for (int i = 0; i < 1024; ++i) {
    const float x = static_cast<float>(i) * 32.0f;
    float y;
    if (x <= knee) {
      y = x;
    } else {
      y = knee + (32767.0f - knee) * (1.0f - expf(-(x - knee) / 2500.0f));
    }
    if (y > 32767.0f) y = 32767.0f;
    s_softClipLut[i] = static_cast<int16_t>(y + 0.5f);
  }
}

static bool pushCommand(const AudioCommand& cmd) {
  if (!s_audioReady.load(std::memory_order_acquire)) {
    s_metrics.droppedCommands++;
    return false;
  }

  portENTER_CRITICAL(&s_cmdProdMux);
  const uint8_t head = s_cmdHead.load(std::memory_order_relaxed);
  const uint8_t nextHead = static_cast<uint8_t>((head + 1) & (AUDIO_CMD_QUEUE_SIZE - 1));
  const uint8_t tail = s_cmdTail.load(std::memory_order_acquire);
  if (nextHead == tail) {
    portEXIT_CRITICAL(&s_cmdProdMux);
    s_metrics.droppedCommands++;
    return false;  // Queue full; drop rather than block a real-time-ish caller
  }

  s_cmdQueue[head] = cmd;
  s_cmdHead.store(nextHead, std::memory_order_release);

  const uint8_t used = static_cast<uint8_t>((nextHead - tail) & (AUDIO_CMD_QUEUE_SIZE - 1));
  if (used > s_metrics.queueHighWater) s_metrics.queueHighWater = used;
  portEXIT_CRITICAL(&s_cmdProdMux);
  return true;
}

// Picks a free voice, or the lowest-priority quietest voice if all are busy.
// Returns nullptr when every active voice outranks the incoming command.
static Voice* allocateVoice(uint8_t priority) {
  Voice* candidate = nullptr;
  int32_t minLevel = 0x7FFFFFFF;
  uint8_t minPriority = 0xFF;

  for (int i = 0; i < AUDIO_MAX_VOICES; ++i) {
    if (!s_voices[i].isActive()) {
      return &s_voices[i];
    }
    const uint8_t p = s_voices[i].priority();
    const int32_t lvl = s_voices[i].currentLevel();
    if (p < minPriority || (p == minPriority && lvl < minLevel)) {
      candidate = &s_voices[i];
      minPriority = p;
      minLevel = lvl;
    }
  }

  if (candidate != nullptr && priority >= candidate->priority()) {
    return candidate;
  }
  return nullptr;
}

static void processCommands() {
  uint8_t tail = s_cmdTail.load(std::memory_order_relaxed);
  const uint8_t head = s_cmdHead.load(std::memory_order_acquire);

  while (tail != head) {
    const AudioCommand& cmd = s_cmdQueue[tail];

    switch (cmd.type) {
      case CMD_PLAY_VOICE: {
        Voice* v = allocateVoice(cmd.voice.priority);
        if (v == nullptr) {
          s_metrics.rejectedVoices++;
          break;
        }
        if (v->isActive()) {
          s_metrics.voiceSteals++;
          v->stop();  // v is the quietest voice, so the click is minimal
        }
        v->trigger(cmd.voice.phaseInc,
                   cmd.voice.mix,
                   cmd.voice.attackMs,
                   cmd.voice.decayMs,
                   cmd.voice.expDecay,
                   cmd.voice.priority,
                   cmd.voice.gains);
        break;
      }
      case CMD_SET_MASTER_VOL:
        s_masterGainQ15 = cmd.masterGainQ15;
        break;
      case CMD_STOP_ALL:
        for (int i = 0; i < AUDIO_MAX_VOICES; ++i) {
          s_voices[i].release();
        }
        break;
    }

    tail = static_cast<uint8_t>((tail + 1) & (AUDIO_CMD_QUEUE_SIZE - 1));
    s_cmdTail.store(tail, std::memory_order_release);
  }
}

bool audioInit() {
  initWavetables();
  buildSoftClipLut();

  if (!i2sOutputInit()) {
    return false;
  }
  if (!startAudioTask()) {
    return false;
  }

  s_audioReady.store(true, std::memory_order_release);
  return true;
}

bool audioIsReady() {
  return s_audioReady.load(std::memory_order_acquire);
}

void audioSetMasterVolume(uint8_t percent) {
  if (percent > 100) percent = 100;
  s_masterVolumePercent = percent;
  AudioCommand cmd = {};
  cmd.type = CMD_SET_MASTER_VOL;
  cmd.masterGainQ15 = static_cast<int16_t>((static_cast<int32_t>(percent) * 32767) / 100);
  pushCommand(cmd);
}

uint8_t audioGetMasterVolume() {
  return s_masterVolumePercent;
}

bool audioPlayVoice(const VoiceParams& params) {
  AudioCommand cmd = {};
  cmd.type = CMD_PLAY_VOICE;
  cmd.voice = params;
  return pushCommand(cmd);
}

bool audioPlayTone(float freqHz, WaveMix mix, uint16_t durationMs, int16_t azimuthDeg) {
  VoiceParams p = {};
  p.phaseInc = freqToPhaseInc(freqHz);
  p.mix = mix;
  p.attackMs = 2;
  p.decayMs = durationMs;
  p.expDecay = true;
  p.priority = 1;
  azimuthToSpeakerGains(azimuthDeg, p.gains);
  return audioPlayVoice(p);
}

bool audioPlayOnSpeaker(float freqHz, WaveMix mix, uint16_t durationMs, SpeakerId speaker) {
  if (speaker >= AUDIO_NUM_CHANNELS) return false;

  VoiceParams p = {};
  p.phaseInc = freqToPhaseInc(freqHz);
  p.mix = mix;
  p.attackMs = 2;
  p.decayMs = durationMs;
  p.expDecay = true;
  p.priority = 1;
  p.gains[speaker] = 32767;
  return audioPlayVoice(p);
}

void audioStopAll() {
  AudioCommand cmd = {};
  cmd.type = CMD_STOP_ALL;
  pushCommand(cmd);
}

void audioSelfTest() {
  // Phase 1: one channel at a time, distinct pitch per channel.
  struct SelfTestStep {
    SpeakerId speaker;
    float freqHz;
    const char* name;
  };
  static const SelfTestStep steps[4] = {
      {SPEAKER_FL, 440.0f, "FRONT-LEFT  440 Hz"},
      {SPEAKER_FR, 660.0f, "FRONT-RIGHT 660 Hz"},
      {SPEAKER_RL, 880.0f, "REAR-LEFT   880 Hz"},
      {SPEAKER_RR, 1320.0f, "REAR-RIGHT 1320 Hz"},
  };

  Serial.println("[SELFTEST] phase 1: one speaker at a time");
  for (int i = 0; i < 4; ++i) {
    audioStopAll();
    delay(150);
    Serial.printf("[SELFTEST] expect %s on its own speaker\n", steps[i].name);
    audioPlayOnSpeaker(steps[i].freqHz, WAVE_SINE, 900, steps[i].speaker);
    delay(1000);
  }

  // Phase 2: all four channels at once. A correctly wired rig gives one pitch
  // per speaker; a broken one gives every speaker the whole chord.
  audioStopAll();
  delay(200);
  Serial.println("[SELFTEST] phase 2: all four channels at once (expect one pitch per speaker)");
  for (int ch = 0; ch < AUDIO_NUM_CHANNELS; ++ch) {
    VoiceParams p = {};
    p.phaseInc = freqToPhaseInc(steps[ch].freqHz);
    p.mix = WAVE_SINE;
    p.attackMs = 5;
    p.decayMs = 2500;
    p.expDecay = false;
    p.priority = 1;
    p.gains[ch] = 32767;
    audioPlayVoice(p);
  }
  delay(2600);
  audioStopAll();
  delay(200);
  Serial.println("[SELFTEST] done");
}

void audioRenderBlock(int16_t* outInterleaved, int frames) {
  processCommands();

  const int totalSamples = frames * AUDIO_NUM_CHANNELS;
  for (int i = 0; i < totalSamples; ++i) {
    s_mixBus[i] = 0;
  }

  uint8_t active = 0;
  for (int v = 0; v < AUDIO_MAX_VOICES; ++v) {
    if (s_voices[v].isActive()) {
      s_voices[v].render(s_mixBus, frames);
      if (s_voices[v].isActive()) active++;
    }
  }
  s_metrics.activeVoices = active;

  // Apply master volume, then a soft-knee limiter instead of hard clipping.
  const int32_t master = s_masterGainQ15;
  for (int i = 0; i < totalSamples; ++i) {
    int32_t s = (s_mixBus[i] * master) >> 15;

#if AUDIO_ENABLE_SOFT_CLIP
    const int32_t magnitude = (s < 0) ? -s : s;
    const int32_t idx = (magnitude > 32767) ? 1023 : (magnitude >> 5);
    const int16_t limited = s_softClipLut[idx];
    outInterleaved[i] = (s < 0) ? static_cast<int16_t>(-limited) : limited;
#else
    if (s > 32767) s = 32767;
    else if (s < -32768) s = -32768;
    outInterleaved[i] = static_cast<int16_t>(s);
#endif
  }

  s_metrics.renderedBlocks++;
}

void audioMetricsSetLoad(uint32_t avgPermille, uint32_t peakPermille) {
  s_metrics.cpuLoadPermille = avgPermille;
  s_metrics.peakLoadPermille = peakPermille;
}

void audioMetricsNoteI2sError() {
  s_metrics.i2sWriteErrors++;
}

AudioMetrics audioGetMetrics() {
  AudioMetrics out;
  out.renderedBlocks = s_metrics.renderedBlocks;
  out.droppedCommands = s_metrics.droppedCommands;
  out.voiceSteals = s_metrics.voiceSteals;
  out.rejectedVoices = s_metrics.rejectedVoices;
  out.i2sWriteErrors = s_metrics.i2sWriteErrors;
  out.cpuLoadPermille = s_metrics.cpuLoadPermille;
  out.peakLoadPermille = s_metrics.peakLoadPermille;
  out.activeVoices = s_metrics.activeVoices;
  out.queueHighWater = s_metrics.queueHighWater;
  return out;
}
