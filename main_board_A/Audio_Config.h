#ifndef AUDIO_CONFIG_H
#define AUDIO_CONFIG_H

#include <stdint.h>

// ============================================================================
// Audio subsystem configuration (ESP32-C6, 2x MAX98357A stereo)
// ============================================================================

// Sample rate in Hz (MAX98357A supports 8, 16, 32, 44.1, 48 kHz).
// 32 kHz keeps the single-core C6 comfortably within real time.
#define AUDIO_SAMPLE_RATE 32000

// Rendering block size and DMA buffering (128 frames = 4.0 ms at 32 kHz).
#define AUDIO_BLOCK_FRAMES 128
#define AUDIO_DMA_BUF_COUNT 6

// 2 logical audio channels (Left, Right).
//
// AUDIO_I2S_USE_TDM:
//   1 (default): 8-slot TDM frame (slot 0 = Left [SD=5V, GAIN=GND],
//                slot 1 = Right [SD=5V, GAIN=5V], slots 2..7 = zero).
//                Matches the existing FL/FR MAX98357A wiring with zero hardware changes.
//   0          : standard Philips I2S stereo (requires SD channel-select resistor
//                on the Right MAX98357A).
#define AUDIO_NUM_CHANNELS 2
#define AUDIO_I2S_USE_TDM 1
#define AUDIO_TDM_TOTAL_SLOTS 8
#define AUDIO_TDM_WS_WIDTH 1  // 1 BCLK sync pulse -> MAX98357A detects TDM mode
#define AUDIO_TDM_BIT_SHIFT 1  // data starts one BCLK after the sync edge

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

// ESP32-C6 I2S pins wired in parallel to both MAX98357A boards.
// Plain I/O, no strapping roles, no conflict with the rig's I2C (22/23) and
// ultrasonic (18-21) pins documented in docs/WIRING.md.
// Note: On generic clones, BCLK is sometimes labeled RCLK.
#define AUDIO_PIN_BCLK 1
#define AUDIO_PIN_LRC 2
#define AUDIO_PIN_DOUT 3

// Speaker channel indices matching the TDM slot strapping on each MAX98357A.
enum SpeakerId : uint8_t {
  SPEAKER_LEFT = 0,   // Left  (TDM Slot 0: SD=Vin, GAIN=GND)
  SPEAKER_RIGHT = 1,  // Right (TDM Slot 1: SD=Vin, GAIN=Vin)
  SPEAKER_FL = SPEAKER_LEFT,
  SPEAKER_FR = SPEAKER_RIGHT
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
