#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

#include "TelemetryPacket.h"

// ----------------------------------------------------------------------------
// Node B - handheld radar display (ESP32-C6 + ST7735 TFT via SPI)
// ----------------------------------------------------------------------------
#define TFT_SCLK 6
#define TFT_MOSI 7
#define TFT_CS 12
#define TFT_DC 13
#define TFT_RST 0

// Set to 1 to run standalone simulated obstacles without Node A.
#define NODE_B_DEMO_MODE 0
#define TELEMETRY_ESPNOW_CHANNEL 1
#define LINK_TIMEOUT_MS 2000UL
#define DISPLAY_REFRESH_MS 100UL

Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

#define NUM_SENSORES 6
#define MAX_DIST_MM 1800

// ST7735 16-bit RGB565 orange (not predefined in all Adafruit_ST7735 versions)
static constexpr uint16_t kColorOrange = 0xFD20;

int centroX;
int centroY;
int raio;

// Nominal sector angles matching SpatialTypes.h:
// 0=FRONT, 1=FL, 2=FR, 3=LEFT, 4=RIGHT, 5=REAR
const int angulos[NUM_SENSORES] = {0, -45, 45, -90, 90, 180};

// Shared ESP-NOW receive buffer (written from Wi-Fi task, read from loop)
static portMUX_TYPE s_rxMux = portMUX_INITIALIZER_UNLOCKED;
static TelemetryPacket s_rxPacket = {};
static uint32_t s_lastPacketMs = 0;
static bool s_hasPacket = false;
static bool s_newPacketPending = false;

static uint32_t s_lastDrawMs = 0;
static bool s_lastLinkAlive = false;
#if !NODE_B_DEMO_MODE
static uint32_t s_lastAckTxMs = 0;
static bool s_espNowReady = false;
#endif

#if !NODE_B_DEMO_MODE
static void formatMacStr(const uint8_t mac[6], char* out, size_t len) {
  snprintf(out, len, "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void printMacAddresses() {
  uint8_t localMac[6] = {0};
  if (esp_wifi_get_mac(WIFI_IF_STA, localMac) == ESP_OK) {
    char macStr[18];
    formatMacStr(localMac, macStr, sizeof(macStr));
    Serial.printf("[MAC] Node B STA MAC : %s  (C: {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X})\n",
                  macStr, localMac[0], localMac[1], localMac[2],
                  localMac[3], localMac[4], localMac[5]);
  }
  char cfgB[18], cfgA[18];
  formatMacStr(kNodeBMac, cfgB, sizeof(cfgB));
  formatMacStr(kNodeAMac, cfgA, sizeof(cfgA));
  Serial.printf("[MAC] Configured B   : %s\n", cfgB);
  Serial.printf("[MAC] Peer Node A    : %s%s\n", cfgA,
                telemetryIsBroadcastMac(kNodeAMac)
                    ? " (BROADCAST placeholder - set GSE_NODE_A_MAC in TelemetryPacket.h)"
                    : "");
}

static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (data == nullptr || len != static_cast<int>(sizeof(TelemetryPacket))) {
    return;
  }
  if (!telemetryIsBroadcastMac(kNodeAMac)) {
    if (info == nullptr || info->src_addr == nullptr ||
        !telemetryMacEquals(info->src_addr, kNodeAMac)) {
      return;
    }
  }

  TelemetryPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (!telemetryValidate(pkt)) {
    return;
  }

  portENTER_CRITICAL(&s_rxMux);
  s_rxPacket = pkt;
  s_lastPacketMs = millis();
  s_hasPacket = true;
  s_newPacketPending = true;
  portEXIT_CRITICAL(&s_rxMux);
}

static bool initEspNowReceiver() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);

  if (esp_wifi_set_channel(TELEMETRY_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("[ERR] Failed to set Wi-Fi channel.");
    return false;
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] esp_now_init failed.");
    return false;
  }
  if (esp_now_register_recv_cb(onEspNowRecv) != ESP_OK) {
    Serial.println("[ERR] esp_now_register_recv_cb failed.");
    return false;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kNodeAMac, 6);
  peer.ifidx = WIFI_IF_STA;
  peer.channel = TELEMETRY_ESPNOW_CHANNEL;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[ERR] Failed to add Node A ESP-NOW peer.");
    return false;
  }

  s_espNowReady = true;
  printMacAddresses();
  Serial.printf("[OK] Node B ESP-NOW listening on ch %d (%s peer Node A)\n",
                TELEMETRY_ESPNOW_CHANNEL,
                telemetryIsBroadcastMac(kNodeAMac) ? "broadcast" : "unicast");
  return true;
}
#endif

static uint16_t colorForZone(uint8_t zone) {
  switch (zone) {
    case 1:
    case 2:
      return ST77XX_GREEN;
    case 3:
      return ST77XX_YELLOW;
    case 4:
      return kColorOrange;
    case 5:
      return ST77XX_RED;
    default:
      return ST77XX_WHITE;
  }
}

#if NODE_B_DEMO_MODE
static void simularLeituras(TelemetryPacket& pkt) {
  memset(&pkt, 0, sizeof(pkt));
  pkt.onlineMask = 0x3F;
  for (int i = 0; i < NUM_SENSORES; ++i) {
    const uint16_t d = static_cast<uint16_t>(random(250, 2000));
    pkt.azimuthDeg[i] = static_cast<int16_t>(angulos[i]);
    if (d <= MAX_DIST_MM) {
      pkt.distMm[i] = d;
      pkt.validMask |= static_cast<uint8_t>(1u << i);
      if (d > 1400) pkt.zone[i] = 1;
      else if (d > 1000) pkt.zone[i] = 2;
      else if (d > 700) pkt.zone[i] = 3;
      else if (d > 450) pkt.zone[i] = 4;
      else pkt.zone[i] = 5;
    }
  }
}
#endif

static void desenharRadar() {
  tft.fillScreen(ST77XX_BLACK);

  // Tres circulos de referencia
  for (int i = 1; i <= 3; ++i) {
    tft.drawCircle(centroX, centroY, i * raio / 3, ST77XX_WHITE);
  }

  // Linhas dos seis setores
  for (int i = 0; i < NUM_SENSORES; ++i) {
    const float theta = angulos[i] * PI / 180.0f;
    const int x = centroX + static_cast<int>(roundf(raio * sinf(theta)));
    const int y = centroY - static_cast<int>(roundf(raio * cosf(theta)));
    tft.drawLine(centroX, centroY, x, y, ST77XX_WHITE);
  }
}

static void desenharObstaculo(uint16_t distancia, int16_t angulo, uint8_t zone, bool headHazard) {
  if (distancia == 0 || distancia > MAX_DIST_MM || zone == 0) {
    return;
  }

  const float r = static_cast<float>(distancia) * static_cast<float>(raio) / MAX_DIST_MM;
  const float theta = static_cast<float>(angulo) * PI / 180.0f;
  const int x = centroX + static_cast<int>(roundf(r * sinf(theta)));
  const int y = centroY - static_cast<int>(roundf(r * cosf(theta)));

  const uint16_t color = colorForZone(zone);
  tft.fillCircle(x, y, 3, color);
  if (headHazard) {
    tft.drawCircle(x, y, 5, ST77XX_RED);
  }
}

static void printSectorText(int x, int y, const char* label, const TelemetryPacket& pkt, uint8_t idx, bool linkAlive) {
  tft.setCursor(x, y);
  tft.setTextColor(ST77XX_WHITE);
  tft.print(label);

  tft.setCursor(x, y + 9);
  if (!linkAlive) {
    tft.setTextColor(ST77XX_RED);
    tft.print("--");
    return;
  }

  const bool online = (pkt.onlineMask & static_cast<uint8_t>(1u << idx)) != 0;
  const bool valid = (pkt.validMask & static_cast<uint8_t>(1u << idx)) != 0;
  const uint16_t dist = pkt.distMm[idx];

  if (!online) {
    tft.setTextColor(ST77XX_RED);
    tft.print("OFF");
  } else if (!valid || dist == 0 || dist > MAX_DIST_MM) {
    tft.setTextColor(ST77XX_WHITE);
    tft.print("--");
  } else {
    tft.setTextColor(colorForZone(pkt.zone[idx]));
    tft.print(dist / 10);
    tft.print("cm");
  }
}

static void mostrarValoresNoEcra(const TelemetryPacket& pkt, bool linkAlive) {
  tft.setFont(NULL);
  tft.setTextSize(1);
  tft.setTextWrap(false);

  const int largura = tft.width();
  const int altura = tft.height();

  const int x1 = 2;
  const int x2 = largura / 3 + 2;
  const int x3 = 2 * largura / 3 + 2;

  const int y1 = 2;
  const int y2 = altura - 18;

  // Superior: FE (1), F (0), FD (2)
  printSectorText(x1, y1, "FE:", pkt, 1, linkAlive);
  printSectorText(x2, y1, "F:", pkt, 0, linkAlive);
  printSectorText(x3, y1, "FD:", pkt, 2, linkAlive);

  // Inferior: E (3), T (5), D (4)
  printSectorText(x1, y2, "E:", pkt, 3, linkAlive);
  printSectorText(x2, y2, "T:", pkt, 5, linkAlive);
  printSectorText(x3, y2, "D:", pkt, 4, linkAlive);

  // Link / health status badge (top-right corner above radar)
  tft.setCursor(largura - 46, y1 + 18);
  if (!linkAlive) {
    tft.setTextColor(ST77XX_RED);
    tft.print("NO LINK");
  } else if ((pkt.flags & GSE_FLAG_DEGRADED) != 0) {
    tft.setTextColor(ST77XX_YELLOW);
    tft.print("DEG");
  } else {
    tft.setTextColor(ST77XX_GREEN);
    tft.print("OK");
  }
}

static void atualizarLCD(const TelemetryPacket& pkt, bool linkAlive) {
  desenharRadar();

  if (linkAlive) {
    for (int i = 0; i < NUM_SENSORES; ++i) {
      const bool online = (pkt.onlineMask & static_cast<uint8_t>(1u << i)) != 0;
      const bool valid = (pkt.validMask & static_cast<uint8_t>(1u << i)) != 0;
      if (online && valid) {
        const bool hazard = (pkt.headHazardMask & static_cast<uint8_t>(1u << i)) != 0;
        desenharObstaculo(pkt.distMm[i], pkt.azimuthDeg[i], pkt.zone[i], hazard);
      }
    }
  }

  // Utilizador no centro
  tft.fillCircle(centroX, centroY, 3, ST77XX_WHITE);
  tft.drawCircle(centroX, centroY, 5, ST77XX_WHITE);

  mostrarValoresNoEcra(pkt, linkAlive);
}

void setup() {
  Serial.begin(115200);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(0);
  tft.setTextWrap(false);

  centroX = tft.width() / 2;
  centroY = tft.height() / 2;
  raio = min(tft.width() / 2 - 5, tft.height() / 2 - 25);

#if NODE_B_DEMO_MODE
  TelemetryPacket demo;
  simularLeituras(demo);
  atualizarLCD(demo, true);
  s_lastDrawMs = millis();
  Serial.println("[OK] Node B running in DEMO mode.");
#else
  initEspNowReceiver();
  TelemetryPacket empty = {};
  atualizarLCD(empty, false);
  s_lastDrawMs = millis();
  s_lastLinkAlive = false;
  Serial.println("[OK] Node B waiting for Node A ESP-NOW telemetry...");
#endif
}

void loop() {
  const uint32_t now = millis();

#if NODE_B_DEMO_MODE
  if (now - s_lastDrawMs >= 1000) {
    s_lastDrawMs = now;
    TelemetryPacket demo;
    simularLeituras(demo);
    atualizarLCD(demo, true);
  }
  delay(20);
#else
  TelemetryPacket pkt = {};
  bool hasPkt = false;
  bool newPkt = false;
  uint32_t lastPktMs = 0;
  const bool refreshDue = (now - s_lastDrawMs) >= DISPLAY_REFRESH_MS;

  portENTER_CRITICAL(&s_rxMux);
  hasPkt = s_hasPacket;
  newPkt = s_newPacketPending;
  lastPktMs = s_lastPacketMs;
  if (hasPkt) {
    pkt = s_rxPacket;
  }
  if (newPkt && refreshDue) {
    s_newPacketPending = false;
  }
  portEXIT_CRITICAL(&s_rxMux);

  const bool linkAlive = hasPkt && ((now - lastPktMs) <= LINK_TIMEOUT_MS);
  const bool linkChanged = (linkAlive != s_lastLinkAlive);

  if ((newPkt || linkChanged) && refreshDue) {
    s_lastDrawMs = now;
    s_lastLinkAlive = linkAlive;
    atualizarLCD(pkt, linkAlive);
  }

  if (s_espNowReady && linkAlive && (now - s_lastAckTxMs) >= 1000UL) {
    s_lastAckTxMs = now;
    TelemetryAckPacket ack = {};
    ack.lastRxSeq = pkt.seq;
    ack.uptimeMs = now;
    telemetryAckFinalize(ack);
    esp_now_send(kNodeAMac, reinterpret_cast<const uint8_t*>(&ack), sizeof(ack));
  }

  delay(20);
#endif
}
