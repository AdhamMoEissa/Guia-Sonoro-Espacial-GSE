#ifndef AUDIO_CONFIG_H
#define AUDIO_CONFIG_H

#include <stdint.h>

// ============================================================================
// Audio subsystem configuration (ESP32-C6, 4x MAX98357A on one TDM bus)
// ============================================================================

// Sample rate in Hz (MAX98357A supports 8, 16, 32, 44.1, 48 kHz).
// 32 kHz keeps the single-core C6 comfortably within real time.
#define AUDIO_SAMPLE_RATE 32000

// Rendering block size and DMA buffering (128 frames = 4.0 ms at 32 kHz).
#define AUDIO_BLOCK_FRAMES 128
#define AUDIO_DMA_BUF_COUNT 6

// 4 active speaker channels packed inside an 8-slot TDM frame (128 BCLKs/frame,
// which is required for MAX98357A to lock into 16-bit TDM mode).
#define AUDIO_NUM_CHANNELS 4
#define AUDIO_TDM_TOTAL_SLOTS 8

// Polyphony, command queue and envelope limits.
#define AUDIO_MAX_VOICES 8
#define AUDIO_CMD_QUEUE_SIZE 64  // Must be a power of 2

// FreeRTOS audio task configuration.
#define AUDIO_TASK_PRIORITY 5
#define AUDIO_TASK_STACK_BYTES 4096

// Release ramp used by audioStopAll()/voice stealing (avoids clicks).
#define AUDIO_RELEASE_MS 6
#define AUDIO_MIN_ATTACK_MS 1
#define AUDIO_MAX_ATTACK_MS 500

// I2S write timeout. A stalled bus must never spin the audio task at 100 %.
#define AUDIO_I2S_WRITE_TIMEOUT_MS 20

// Soft-knee limiter on the final mix (1 = enabled). Prevents hard clipping when
// several voices plus system cues coincide.
#define AUDIO_ENABLE_SOFT_CLIP 1

// ESP32-C6 I2S pins wired in parallel to all 4 MAX98357A boards.
// Plain I/O, no strapping roles, no conflict with the rig's I2C (22/23) and
// ultrasonic (18-21) pins documented in docs/WIRING.md.
// Note: On generic clones, BCLK is sometimes labeled RCLK.
#define AUDIO_PIN_BCLK 1
#define AUDIO_PIN_LRC 2
#define AUDIO_PIN_DOUT 3

// Speaker slot indices matching the TDM slot strapping on each MAX98357A.
enum SpeakerId : uint8_t {
  SPEAKER_FL = 0,  // Front-Left  (Slot 0: SD=Vin, GAIN=GND)
  SPEAKER_FR = 1,  // Front-Right (Slot 1: SD=Vin, GAIN=Vin)
  SPEAKER_RL = 2,  // Rear-Left   (Slot 2: SD=Vin, GAIN=Float)
  SPEAKER_RR = 3   // Rear-Right  (Slot 3: SD=Vin, GAIN=100k to Vin)
};

// Oscillator blend weights in Q15 format (0 = off, 32767 = full scale).
struct WaveMix {
  int16_t sine;
  int16_t saw;
  int16_t square;
};

// Ready-to-use waveform presets.
static constexpr WaveMix WAVE_SINE = {32767, 0, 0};
static constexpr WaveMix WAVE_SAW = {0, 32767, 0};
static constexpr WaveMix WAVE_SQUARE = {0, 0, 32767};
static constexpr WaveMix WAVE_PLUCK_MIX = {16384, 11468, 4915};  // 50/35/15 %

#endif  // AUDIO_CONFIG_H
