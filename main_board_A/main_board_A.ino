#include <Arduino.h>

#include "AudioEngineAdapter.h"
#include "Audio_Engine.h"
#include "Config.h"
#include "Spatial_Nav.h"
#include "SonificationEngine.h"
#include "Telemetry.h"

// ----------------------------------------------------------------------------
// Node A - wearable sensing + stereo spatial sonification
// ----------------------------------------------------------------------------
// Task layout (single-core ESP32-C6, priority based):
//   prio 5  AudioTask      fixed-point render -> I2S TDM DMA
//   prio 3  SonifyTask     100 Hz mapping + voice scheduling
//   prio 2  SensorTask     50 Hz IMU / ToF / ultrasonic fusion
//   prio 1  TelemetryTask  10 Hz ESP-NOW broadcast + Serial CLI
// ----------------------------------------------------------------------------

#if GSE_SENSORS_ENABLED
static SonificationEngine s_sonification;
static AudioEngineAdapter s_audioAdapter;
#endif

static void printBanner() {
  Serial.println();
  Serial.println("============================================================");
  Serial.println(" SpatialAssist / GSE - Node A (wearable)");
  Serial.printf(" Firmware %d.%d.%d | target ESP32-C6\n", GSE_FW_VERSION_MAJOR,
                GSE_FW_VERSION_MINOR, GSE_FW_VERSION_PATCH);
  Serial.println(" 8x8 ToF + 3x single-zone ToF + 2x ultrasonic + IMU");
#if AUDIO_I2S_USE_TDM
  Serial.println(" 2-channel stereo TDM audio (MAX98357A x2)");
#else
  Serial.println(" 2-channel stereo I2S audio (MAX98357A x2)");
#endif
  Serial.println("============================================================");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  printBanner();

  const bool audioOk = audioInit();
  if (audioOk) {
    audioSetMasterVolume(AUDIO_DEFAULT_MASTER_VOLUME);
#if AUDIO_I2S_USE_TDM
    Serial.println("[OK] Audio engine running (32 kHz, 2-ch stereo TDM).");
#else
    Serial.println("[OK] Audio engine running (32 kHz, 2-ch stereo I2S).");
#endif
#if GSE_AUDIO_SELF_TEST
    Serial.println("[SELFTEST] starting speaker routing test...");
    audioSelfTest();
#endif
  } else {
    Serial.println("[ERR] Audio engine failed to initialise.");
  }

#if GSE_SENSORS_ENABLED
  const bool spatialOk = spatialInit();
  if (!spatialOk) {
    Serial.println("[ERR] Sensor layer failed to initialise.");
  }

  s_sonification.begin(millis());

  if (!spatialStartTask()) {
    Serial.println("[ERR] Could not start sensor task.");
  }
  if (audioOk && !startSonificationTask(s_sonification, s_audioAdapter)) {
    Serial.println("[ERR] Could not start sonification task.");
  }
#else
  Serial.println("[INFO] Sensors disabled (GSE_SENSORS_ENABLED=0) - audio-only mode.");
#endif

  if (!telemetryInit()) {
    Serial.println("[WARN] ESP-NOW telemetry unavailable; Serial CLI still active.");
  }
  if (!telemetryStartTask()) {
    Serial.println("[ERR] Could not start telemetry task.");
  }

  Serial.println("[OK] Node A running. Send 'h' over Serial for CLI help.");
}

void loop() {
  // All work happens in the three FreeRTOS tasks. Keep loop() idle so it never
  // competes with real-time audio scheduling.
  delay(1000);
}
