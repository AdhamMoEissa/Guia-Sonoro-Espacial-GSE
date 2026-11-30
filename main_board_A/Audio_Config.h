#ifndef AUDIO_CONFIG_H
#define AUDIO_CONFIG_H

#include <stdint.h>

// Sample rate in Hz (MAX98357A supports 8, 16, 32, 44.1, 48 kHz).
// Change to 16000 if you want a lower-CPU fallback.
#define AUDIO_SAMPLE_RATE      32000

// Rendering block size and DMA buffering (128 frames = 4.0 ms at 32 kHz).
#define AUDIO_BLOCK_FRAMES     128
#define AUDIO_DMA_BUF_COUNT    6

// 4 active speaker channels packed inside an 8-slot TDM frame (128 BCLKs/frame,
// which is required for MAX98357A to lock into 16-bit TDM mode).
#define AUDIO_NUM_CHANNELS     4
#define AUDIO_TDM_TOTAL_SLOTS  8

// Polyphony and command queue limits.
#define AUDIO_MAX_VOICES       8
#define AUDIO_CMD_QUEUE_SIZE   32  // Must be a power of 2

// FreeRTOS audio task configuration.
#define AUDIO_TASK_PRIORITY    5
#define AUDIO_TASK_STACK_BYTES 4096

// Set to 1 to print measured audio CPU load to Serial every 2 seconds.
#define AUDIO_DEBUG_CPU_LOAD   1

// ESP32-C6 I2S pins wired in parallel to all 4 MAX98357A boards.
// Note: On generic clones, BCLK is sometimes labeled RCLK.
#define AUDIO_PIN_BCLK         18
#define AUDIO_PIN_LRC          19
#define AUDIO_PIN_DOUT         20

// Speaker slot indices matching the TDM slot strapping on each MAX98357A.
enum SpeakerId : uint8_t {
  SPEAKER_FL = 0, // Front-Left  (Slot 0: SD=Vin, GAIN=GND)
  SPEAKER_FR = 1, // Front-Right (Slot 1: SD=Vin, GAIN=Vin)
  SPEAKER_RL = 2, // Rear-Left   (Slot 2: SD=Vin, GAIN=Float)
  SPEAKER_RR = 3  // Rear-Right  (Slot 3: SD=Vin, GAIN=100k to Vin)
};

// Oscillator blend weights in Q15 format (0 = off, 32767 = full scale).
struct WaveMix {
  int16_t sine;
  int16_t saw;
  int16_t square;
};

// Ready-to-use waveform presets.
static constexpr WaveMix WAVE_SINE      = {32767,     0,     0};
static constexpr WaveMix WAVE_SAW       = {    0, 32767,     0};
static constexpr WaveMix WAVE_SQUARE    = {    0,     0, 32767};
static constexpr WaveMix WAVE_PLUCK_MIX = {16384, 11468,  4915}; // 50% sine, 35% saw, 15% square

#endif // AUDIO_CONFIG_H
