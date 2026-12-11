#include "Telemetry.h"

#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Audio_Engine.h"
#include "Config.h"
#include "SpatialTypes.h"
#include "Spatial_Nav.h"
#include "TelemetryPacket.h"

static bool s_espNowReady = false;
static bool s_taskStarted = false;
static bool s_serialStatusEnabled = (TELEMETRY_SERIAL_STATUS_DEFAULT != 0);
static bool s_tofOneLineEnabled = (TELEMETRY_TOF_ONELINE_DEFAULT != 0);

static uint32_t s_seq = 0;
static uint32_t s_txOk = 0;
static uint32_t s_txErr = 0;
static std::atomic<uint32_t> s_txAckOk{0};
static std::atomic<uint32_t> s_txAckFail{0};
static std::atomic<uint32_t> s_peerAckCount{0};
static std::atomic<uint32_t> s_lastPeerAckMs{0};

static void formatMacStr(const uint8_t mac[6], char* out, size_t len) {
  snprintf(out, len, "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void printMacAddresses() {
  uint8_t localMac[6] = {0};
  if (esp_wifi_get_mac(WIFI_IF_STA, localMac) == ESP_OK) {
    char macStr[18];
    formatMacStr(localMac, macStr, sizeof(macStr));
    Serial.printf("[MAC] Node A STA MAC : %s  (C: {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X})\n",
                  macStr, localMac[0], localMac[1], localMac[2],
                  localMac[3], localMac[4], localMac[5]);
  } else {
    Serial.println("[MAC] Node A STA MAC : (Wi-Fi not initialised)");
  }

  char cfgA[18], cfgB[18];
  formatMacStr(kNodeAMac, cfgA, sizeof(cfgA));
  formatMacStr(kNodeBMac, cfgB, sizeof(cfgB));
  Serial.printf("[MAC] Configured A   : %s\n", cfgA);
  Serial.printf("[MAC] Peer Node B    : %s%s\n", cfgB,
                telemetryIsBroadcastMac(kNodeBMac)
                    ? " (BROADCAST placeholder - set GSE_NODE_B_MAC in TelemetryPacket.h)"
                    : "");
}

#if TELEMETRY_ESPNOW_ENABLED
static void onEspNowSent(const esp_now_send_info_t* /*txInfo*/, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    s_txAckOk.fetch_add(1, std::memory_order_relaxed);
  } else {
    s_txAckFail.fetch_add(1, std::memory_order_relaxed);
  }
}

static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (data == nullptr || len != static_cast<int>(sizeof(TelemetryAckPacket))) {
    return;
  }
  if (!telemetryIsBroadcastMac(kNodeBMac)) {
    if (info == nullptr || info->src_addr == nullptr ||
        !telemetryMacEquals(info->src_addr, kNodeBMac)) {
      return;
    }
  }

  TelemetryAckPacket ack;
  memcpy(&ack, data, sizeof(ack));
  if (!telemetryAckValidate(ack)) {
    return;
  }

  s_peerAckCount.fetch_add(1, std::memory_order_relaxed);
  s_lastPeerAckMs.store(millis(), std::memory_order_relaxed);
}
#endif

static void printCliHelp() {
  Serial.println();
  Serial.println("[CLI] Commands:");
  Serial.println("  h / ? : show this help");
  Serial.println("  s     : toggle 1 Hz sensor + audio status log");
  Serial.println("  o     : toggle 1-line optical ToF readout");
  Serial.println("  + / - : master volume +5% / -5%");
  Serial.println("  m     : print audio & ESP-NOW metrics");
  Serial.println("  a     : print local & peer MAC addresses");
  Serial.println("  t     : run 2-speaker stereo routing self-test");
}

static void printMetrics() {
  const AudioMetrics am = audioGetMetrics();
  const uint32_t ackOk = s_txAckOk.load(std::memory_order_relaxed);
  const uint32_t ackFail = s_txAckFail.load(std::memory_order_relaxed);
  const uint32_t peerAcks = s_peerAckCount.load(std::memory_order_relaxed);
  const uint32_t lastAck = s_lastPeerAckMs.load(std::memory_order_relaxed);
  const bool nodeBOnline = (peerAcks > 0) && ((millis() - lastAck) <= 3000UL);
  Serial.printf("[Metrics] vol=%u%% voices=%u/%u cpu=%.1f%% peak=%.1f%% "
                "drops=%lu steals=%lu rej=%lu i2sErr=%lu qMax=%u | "
                "espNow tx=%lu/%lu ack=%lu/%lu nodeB=%s(%lu)\n",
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
                static_cast<unsigned long>(s_txErr),
                static_cast<unsigned long>(ackOk),
                static_cast<unsigned long>(ackFail),
                nodeBOnline ? "ONLINE" : "OFFLINE",
                static_cast<unsigned long>(peerAcks));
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
      case 'o':
      case 'O':
        s_tofOneLineEnabled = !s_tofOneLineEnabled;
        Serial.printf("[CLI] 1-line ToF readout %s\n",
                      s_tofOneLineEnabled ? "ON" : "OFF");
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
      case 'a':
      case 'A':
        printMacAddresses();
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

#if GSE_SENSORS_ENABLED
static void formatTofReading(const SectorState& s, char* buf, size_t len) {
  if (!s.online) {
    snprintf(buf, len, "   OFF");
  } else if (s.stale) {
    snprintf(buf, len, " STALE");
  } else if (!s.targetValid) {
    snprintf(buf, len, "   ---");
  } else {
    snprintf(buf, len, "%4umm", static_cast<unsigned>(s.filteredDistMm));
  }
}

static void printTofOneLine(const SpatialSnapshot& snap) {
  char f[10], fl[10], fr[10], r[10];
  formatTofReading(snap.sectors[sectorIndex(SectorId::FRONT)], f, sizeof(f));
  formatTofReading(snap.sectors[sectorIndex(SectorId::FRONT_LEFT)], fl, sizeof(fl));
  formatTofReading(snap.sectors[sectorIndex(SectorId::FRONT_RIGHT)], fr, sizeof(fr));
  formatTofReading(snap.sectors[sectorIndex(SectorId::REAR)], r, sizeof(r));
  Serial.printf("[ToF] FRONT:%s | FL:%s | FR:%s | REAR:%s\n", f, fl, fr, r);
}
#endif

static void telemetryTaskLoop(void* /*param*/) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastSerialMs = millis();
  uint32_t lastTofLineMs = millis();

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
          kNodeBMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
      if (err == ESP_OK) {
        ++s_txOk;
      } else {
        ++s_txErr;
      }
    }

    if (s_tofOneLineEnabled && (now - lastTofLineMs) >= TELEMETRY_TOF_ONELINE_INTERVAL_MS) {
      lastTofLineMs = now;
#if GSE_SENSORS_ENABLED
      if (haveSnap) {
        printTofOneLine(snap);
      }
#endif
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

  esp_now_register_send_cb(onEspNowSent);
  esp_now_register_recv_cb(onEspNowRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kNodeBMac, 6);
  peer.ifidx = WIFI_IF_STA;
  peer.channel = TELEMETRY_ESPNOW_CHANNEL;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[ERR] Telemetry: failed to add Node B ESP-NOW peer.");
    return false;
  }

  s_espNowReady = true;
  printMacAddresses();
  Serial.printf("[OK] Telemetry ESP-NOW ready (ch %d, 10 Hz %s to Node B).\n",
                TELEMETRY_ESPNOW_CHANNEL,
                telemetryIsBroadcastMac(kNodeBMac) ? "broadcast" : "unicast");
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
