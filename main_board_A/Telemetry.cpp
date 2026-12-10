#include "Telemetry.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "Audio_Engine.h"
#include "Config.h"
#include "SpatialTypes.h"
#include "Spatial_Nav.h"
#include "TelemetryPacket.h"

static bool s_espNowReady = false;
static bool s_taskStarted = false;
static bool s_serialStatusEnabled = (TELEMETRY_SERIAL_STATUS_DEFAULT != 0);

static uint32_t s_seq = 0;
static uint32_t s_txOk = 0;
static uint32_t s_txErr = 0;

static const uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static void printCliHelp() {
  Serial.println();
  Serial.println("[CLI] Commands:");
  Serial.println("  h / ? : show this help");
  Serial.println("  s     : toggle 1 Hz sensor + audio status log");
  Serial.println("  + / - : master volume +5% / -5%");
  Serial.println("  m     : print audio & ESP-NOW metrics");
  Serial.println("  t     : run 4-speaker routing self-test");
}

static void printMetrics() {
  const AudioMetrics am = audioGetMetrics();
  Serial.printf("[Metrics] vol=%u%% voices=%u/%u cpu=%.1f%% peak=%.1f%% "
                "drops=%lu steals=%lu rej=%lu i2sErr=%lu qMax=%u | "
                "espNow ok=%lu err=%lu\n",
                static_cast<unsigned>(audioGetMasterVolume()),
                static_cast<unsigned>(am.activeVoices),
                static_cast<unsigned>(AUDIO_MAX_VOICES),
                am.cpuLoadPermille / 10.0f,
                am.peakLoadPermille / 10.0f,
                static_cast<unsigned long>(am.droppedCommands),
                static_cast<unsigned long>(am.voiceSteals),
                static_cast<unsigned long>(am.rejectedVoices),
                static_cast<unsigned long>(am.i2sWriteErrors),
                static_cast<unsigned>(am.queueHighWater),
                static_cast<unsigned long>(s_txOk),
                static_cast<unsigned long>(s_txErr));
}

static void handleSerialCli() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;

    switch (static_cast<char>(ch)) {
      case 'h':
      case '?':
        printCliHelp();
        break;
      case 's':
      case 'S':
        s_serialStatusEnabled = !s_serialStatusEnabled;
        Serial.printf("[CLI] 1 Hz status streaming %s\n",
                      s_serialStatusEnabled ? "ON" : "OFF");
        break;
      case '+': {
        const uint8_t cur = audioGetMasterVolume();
        const uint8_t next = (cur + 5 > 100) ? 100 : static_cast<uint8_t>(cur + 5);
        audioSetMasterVolume(next);
        Serial.printf("[CLI] volume -> %u%%\n", static_cast<unsigned>(next));
        break;
      }
      case '-': {
        const uint8_t cur = audioGetMasterVolume();
        const uint8_t next = (cur < 5) ? 0 : static_cast<uint8_t>(cur - 5);
        audioSetMasterVolume(next);
        Serial.printf("[CLI] volume -> %u%%\n", static_cast<unsigned>(next));
        break;
      }
      case 'm':
      case 'M':
        printMetrics();
        break;
      case 't':
      case 'T':
        if (audioIsReady()) {
          Serial.println("[CLI] running speaker routing self-test...");
          audioSelfTest();
        } else {
          Serial.println("[CLI] audio not ready.");
        }
        break;
      case '\r':
      case '\n':
        break;
      default:
        break;
    }
  }
}

static void packSnapshot(const SpatialSnapshot& snap, TelemetryPacket& pkt) {
  memset(&pkt, 0, sizeof(pkt));
  pkt.seq = ++s_seq;
  pkt.timestampMs = snap.timestampMs;

  uint8_t flags = 0;
  if (snap.degraded) flags |= GSE_FLAG_DEGRADED;
  if (snap.imuOnline) flags |= GSE_FLAG_IMU_ONLINE;
  flags |= static_cast<uint8_t>((static_cast<uint8_t>(snap.imu.motion) & 0x03u)
                                << GSE_FLAG_MOTION_SHIFT);
  pkt.flags = flags;

  pkt.onlineMask = snap.onlineMask;
  pkt.validMask = snap.validMask;
  pkt.staleMask = snap.staleMask;

  uint8_t hazardMask = 0;
  for (uint8_t i = 0; i < GSE_TELEMETRY_SECTORS; ++i) {
    const SectorState& s = snap.sectors[i];
    pkt.distMm[i] = (s.online && !s.stale && s.targetValid) ? s.filteredDistMm : 0;
    pkt.azimuthDeg[i] = s.targetAzimuthDeg;
    pkt.zone[i] = s.zone;
    if (s.isHeadHazard) {
      hazardMask |= static_cast<uint8_t>(1u << i);
    }
  }
  pkt.headHazardMask = hazardMask;

  pkt.pitchDegX10 = static_cast<int16_t>(lroundf(snap.imu.pitchDeg * 10.0f));
  pkt.rollDegX10 = static_cast<int16_t>(lroundf(snap.imu.rollDeg * 10.0f));

  telemetryFinalize(pkt);
}

static void telemetryTaskLoop(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastSerialMs = millis();

  for (;;) {
    const uint32_t now = millis();

    handleSerialCli();

    SpatialSnapshot snap;
    bool haveSnap = false;
#if GSE_SENSORS_ENABLED
    haveSnap = spatialGetSnapshot(snap, 5);
#endif
    if (!haveSnap) {
      snap = SpatialSnapshot();
      snap.timestampMs = now;
    }

    if (s_espNowReady) {
      TelemetryPacket pkt;
      packSnapshot(snap, pkt);
      const esp_err_t err = esp_now_send(
          kBroadcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
      if (err == ESP_OK) {
        ++s_txOk;
      } else {
        ++s_txErr;
      }
    }

    if (s_serialStatusEnabled && (now - lastSerialMs) >= TELEMETRY_SERIAL_INTERVAL_MS) {
      lastSerialMs = now;
#if GSE_SENSORS_ENABLED
      if (haveSnap) {
        spatialPrintStatus(snap);
      }
#endif
      printMetrics();
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
  }
}

bool telemetryInit() {
#if !TELEMETRY_ESPNOW_ENABLED
  Serial.println("[Telemetry] ESP-NOW disabled in Config.h (CLI only).");
  return true;
#else
  if (s_espNowReady) return true;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);

  if (esp_wifi_set_channel(TELEMETRY_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("[ERR] Telemetry: failed to set Wi-Fi channel.");
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] Telemetry: esp_now_init failed.");
    return false;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcastMac, 6);
  peer.channel = TELEMETRY_ESPNOW_CHANNEL;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[ERR] Telemetry: failed to add ESP-NOW broadcast peer.");
    return false;
  }

  s_espNowReady = true;
  Serial.printf("[OK] Telemetry ESP-NOW ready (ch %d, 10 Hz broadcast).\n",
                TELEMETRY_ESPNOW_CHANNEL);
  return true;
#endif
}

bool telemetryStartTask() {
  if (s_taskStarted) return true;

  BaseType_t ok = xTaskCreate(telemetryTaskLoop,
                              "TelemetryTask",
                              TELEMETRY_TASK_STACK_BYTES,
                              nullptr,
                              TELEMETRY_TASK_PRIORITY,
                              nullptr);
  s_taskStarted = (ok == pdPASS);
  return s_taskStarted;
}
