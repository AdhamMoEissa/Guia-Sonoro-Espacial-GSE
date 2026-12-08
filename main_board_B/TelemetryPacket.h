#ifndef GSE_TELEMETRY_PACKET_H
#define GSE_TELEMETRY_PACKET_H

// ============================================================================
// SpatialAssist / GSE - Node A <-> Node B ESP-NOW binary telemetry packet
// ----------------------------------------------------------------------------
// Keep main_board_A/TelemetryPacket.h and main_board_B/TelemetryPacket.h
// byte-identical so both sketches compile standalone in Arduino IDE / CLI.
// ============================================================================

#include <stddef.h>
#include <stdint.h>

static constexpr uint16_t GSE_TELEMETRY_MAGIC = 0x4753;  // "GS"
static constexpr uint8_t GSE_TELEMETRY_VERSION = 1;
static constexpr uint8_t GSE_TELEMETRY_SECTORS = 6;

// flags bitfield
static constexpr uint8_t GSE_FLAG_DEGRADED = (1u << 0);
static constexpr uint8_t GSE_FLAG_IMU_ONLINE = (1u << 1);
static constexpr uint8_t GSE_FLAG_MOTION_SHIFT = 2;
static constexpr uint8_t GSE_FLAG_MOTION_MASK = (0x03u << GSE_FLAG_MOTION_SHIFT);

struct __attribute__((packed)) TelemetryPacket {
  uint16_t magic;       // GSE_TELEMETRY_MAGIC
  uint8_t version;      // GSE_TELEMETRY_VERSION
  uint8_t flags;        // bit 0: degraded, bit 1: imuOnline, bits 2..3: MotionState
  uint32_t seq;         // monotonic packet sequence counter
  uint32_t timestampMs; // Node A millis()
  uint16_t distMm[GSE_TELEMETRY_SECTORS];     // filtered distance (0 = clear/invalid)
  int16_t azimuthDeg[GSE_TELEMETRY_SECTORS];  // measured azimuth per sector
  uint8_t zone[GSE_TELEMETRY_SECTORS];        // 0 = clear, 1..5 = C4..A4
  uint8_t onlineMask;     // bit i = sector i online
  uint8_t validMask;      // bit i = sector i targetValid
  uint8_t staleMask;      // bit i = sector i stale
  uint8_t headHazardMask; // bit i = sector i head-height hazard
  int16_t pitchDegX10;    // IMU pitch * 10
  int16_t rollDegX10;     // IMU roll * 10
  uint8_t crc8;           // CRC-8/MAXIM (poly 0x07) over preceding bytes
};

static_assert(sizeof(TelemetryPacket) == 51, "TelemetryPacket size mismatch");

inline uint8_t telemetryCrc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x80u) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0x07u);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

inline void telemetryFinalize(TelemetryPacket& pkt) {
  pkt.magic = GSE_TELEMETRY_MAGIC;
  pkt.version = GSE_TELEMETRY_VERSION;
  pkt.crc8 = telemetryCrc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(TelemetryPacket) - 1);
}

inline bool telemetryValidate(const TelemetryPacket& pkt) {
  if (pkt.magic != GSE_TELEMETRY_MAGIC) return false;
  if (pkt.version != GSE_TELEMETRY_VERSION) return false;
  const uint8_t expected =
      telemetryCrc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(TelemetryPacket) - 1);
  return pkt.crc8 == expected;
}

#endif  // GSE_TELEMETRY_PACKET_H
