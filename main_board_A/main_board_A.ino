#include "Audio_Engine.h"

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000);

  if (!audioInit()) {
    Serial.println("[ERR] Audio engine failed to initialize.");
    return;
  }
  audioSetMasterVolume(40);
  Serial.println("[OK] Audio engine running (32 kHz, 4-ch TDM).");
}

void loop() {
  // 1. Test each speaker individually with different waveforms (FL -> FR -> RL -> RR).
  audioPlayOnSpeaker(261.6f, WAVE_SINE,   400, SPEAKER_FL);
  delay(500);
  audioPlayOnSpeaker(329.6f, WAVE_SAW,    400, SPEAKER_FR);
  delay(500);
  audioPlayOnSpeaker(392.0f, WAVE_SQUARE, 400, SPEAKER_RL);
  delay(500);
  audioPlayOnSpeaker(523.3f, WAVE_SINE,   400, SPEAKER_RR);
  delay(600);

  // 2. Play a 4-voice polyphonic chord panned around all 4 virtual directions.
  audioPlayTone(261.6f, WAVE_SINE,      800,   0); // Front
  audioPlayTone(329.6f, WAVE_SAW,       800,  90); // Right
  audioPlayTone(392.0f, WAVE_SQUARE,    800, 180); // Rear
  audioPlayTone(523.3f, WAVE_PLUCK_MIX, 800, 270); // Left
  delay(1200);
}
