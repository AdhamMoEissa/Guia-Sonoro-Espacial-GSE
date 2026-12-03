#ifndef SONIFICATION_ENGINE_H
#define SONIFICATION_ENGINE_H

// Maps the fused spatial snapshot to musical events: pentatonic distance zones,
// perceptual loudness, timbre morphing, IMU-aware habituation and micro-staggered
// scheduling. Emits VoiceCommands through the audio adapter.

#include <stdint.h>

#include "AudioEngineAdapter.h"
#include "Config.h"
#include "SpatialTypes.h"

class SonificationEngine {
 public:
  void begin(uint32_t nowMs);

  void update(const SpatialSnapshot& snapshot, uint32_t nowMs, AudioEngineAdapter& adapter);

 private:
  struct SectorSonify {
    float habituation = 1.0f;
    uint16_t anchorMm = 0;
    uint32_t staticSinceMs = 0;
    uint32_t nextTriggerMs = 0;
    uint8_t lastZone = 0;
  };

  VoiceCommand buildObstacleCommand(const SectorState& sector, const SectorSonify& state) const;
  void scheduleFaultCue(const SpatialSnapshot& snapshot, uint32_t nowMs, AudioEngineAdapter& adapter);

  static float amplitudeForDistance(uint16_t distanceMm);
  static float noteForZone(uint8_t zone);
  static uint16_t pulseIntervalForZone(uint8_t zone);
  static void timbreForDistance(uint16_t distanceMm, float& sine, float& saw, float& square,
                                uint16_t& decayMs);
  static int16_t mixToQ15(float value);

  SectorSonify _sectors[kSectorCount];
  uint32_t _lastTickMs = 0;
  uint32_t _lastGlobalTriggerMs = 0;
  uint32_t _faultCueNextMs = 0;
  uint8_t _faultPulse = 0;
  bool _started = false;
};

// Creates the 100 Hz sonification FreeRTOS task.
bool startSonificationTask(SonificationEngine& engine, AudioEngineAdapter& adapter);

#endif  // SONIFICATION_ENGINE_H
