// Over-the-air packet format (see docs/PACKET_FORMAT.md). Pure C++, no Arduino dependencies,
// so it can be unit-tested on a PC. Big-endian fields, CRC16-CCITT-FALSE at the end.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace gh {

enum : uint8_t { TYPE_HEARTBEAT = 0, TYPE_SOS = 1, TYPE_ACK = 2 };
enum : uint8_t { KIND_MEDICAL = 0, KIND_TRAPPED = 1, KIND_SUPPLIES = 2 };
enum : uint8_t { MOTION_MOVING = 0, MOTION_STILL = 1, MOTION_DROPPED = 2 };
// Flag masks are already in their position inside the SOS "info" byte.
enum : uint8_t { FLAG_CHILD = 1 << 2, FLAG_ELDERLY = 1 << 3, FLAG_INJURED = 1 << 4 };

static const size_t HEADER_LEN = 6;
static const size_t HB_MIN_LEN = 20;     // header + 11 body + count + crc
static const size_t SOS_LEN = 20;
static const size_t ACK_LEN = 11;
static const size_t NBR_LEN = 4;
static const uint8_t MAX_NEIGHBORS = 8;
static const size_t MAX_PACKET = HB_MIN_LEN + NBR_LEN * MAX_NEIGHBORS;   // 52

struct Header {
  uint8_t type, src, ttl, hop;
  uint16_t seq;
};

struct NeighborEntry {          // 4 bytes on air
  uint8_t id;
  uint8_t rssiNeg;              // -RSSI in dBm
  int8_t snr4;                  // SNR x 4
  uint8_t delivery;             // percent 0..100
};

inline uint16_t crc16(const uint8_t* d, size_t n, uint16_t crc = 0xFFFF) {
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

inline void put16(uint8_t* p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
inline void put32(uint8_t* p, int32_t v) {
  uint32_t u = (uint32_t)v;
  p[0] = u >> 24; p[1] = u >> 16; p[2] = u >> 8; p[3] = u;
}
inline uint16_t get16(const uint8_t* p) { return ((uint16_t)p[0] << 8) | p[1]; }

inline size_t finish(uint8_t* out, size_t bodyLen) {
  put16(out + bodyLen, crc16(out, bodyLen));
  return bodyLen + 2;
}

inline size_t writeHeader(uint8_t* o, uint8_t type, uint8_t src, uint16_t seq, uint8_t ttl, uint8_t hop) {
  o[0] = type; o[1] = src; put16(o + 2, seq); o[4] = ttl; o[5] = hop;
  return HEADER_LEN;
}

// Common 11-byte body: battery, lat_e6, lon_e6, hdop_x10, sats
inline size_t writeBody(uint8_t* o, uint8_t battery, int32_t lat, int32_t lon, uint8_t hdop10, uint8_t sats) {
  o[0] = battery > 100 ? 100 : battery;
  put32(o + 1, lat); put32(o + 5, lon);
  o[9] = hdop10; o[10] = sats;
  return 11;
}

inline size_t encodeHeartbeat(uint8_t* out, uint8_t src, uint16_t seq, uint8_t ttl, uint8_t hop,
                              uint8_t battery, int32_t lat, int32_t lon, uint8_t hdop10, uint8_t sats,
                              const NeighborEntry* nb, uint8_t n) {
  if (n > MAX_NEIGHBORS) n = MAX_NEIGHBORS;
  size_t k = writeHeader(out, TYPE_HEARTBEAT, src, seq, ttl, hop);
  k += writeBody(out + k, battery, lat, lon, hdop10, sats);
  out[k++] = n;
  for (uint8_t i = 0; i < n; i++) {
    out[k++] = nb[i].id; out[k++] = nb[i].rssiNeg; out[k++] = (uint8_t)nb[i].snr4; out[k++] = nb[i].delivery;
  }
  return finish(out, k);
}

inline uint8_t packInfo(uint8_t kind, uint8_t flags, uint8_t motion, bool cancel) {
  return (uint8_t)((kind & 0x03) | (flags & (FLAG_CHILD | FLAG_ELDERLY | FLAG_INJURED)) |
                   ((motion & 0x03) << 5) | (cancel ? 0x80 : 0));
}

inline size_t encodeSos(uint8_t* out, uint8_t src, uint16_t seq, uint8_t ttl, uint8_t hop,
                        uint8_t battery, int32_t lat, int32_t lon, uint8_t hdop10, uint8_t sats, uint8_t info) {
  size_t k = writeHeader(out, TYPE_SOS, src, seq, ttl, hop);
  k += writeBody(out + k, battery, lat, lon, hdop10, sats);
  out[k++] = info;
  return finish(out, k);
}

inline size_t encodeAck(uint8_t* out, uint8_t target, uint16_t ackedSeq, uint16_t seq, uint8_t ttl) {
  size_t k = writeHeader(out, TYPE_ACK, 0, seq, ttl, 0);
  out[k++] = target; put16(out + k, ackedSeq); k += 2;
  return finish(out, k);
}

// Length and CRC check; fills h on success.
inline bool validate(const uint8_t* b, size_t len, Header& h) {
  if (len < HEADER_LEN + 2) return false;
  size_t want;
  switch (b[0]) {
    case TYPE_HEARTBEAT: {
      if (len < HB_MIN_LEN) return false;
      uint8_t n = b[17];
      if (n > MAX_NEIGHBORS) return false;
      want = HB_MIN_LEN + NBR_LEN * n;
      break;
    }
    case TYPE_SOS: want = SOS_LEN; break;
    case TYPE_ACK: want = ACK_LEN; break;
    default: return false;
  }
  if (len != want) return false;
  if (crc16(b, len - 2) != get16(b + len - 2)) return false;
  h.type = b[0]; h.src = b[1]; h.seq = get16(b + 2); h.ttl = b[4]; h.hop = b[5];
  return true;
}

// Relay step: ttl-1, hop+1, new CRC. Returns false if the packet must be dropped.
inline bool relayForward(const uint8_t* in, size_t len, uint8_t* out, size_t& outLen) {
  Header h;
  if (!validate(in, len, h) || h.ttl == 0) return false;
  memcpy(out, in, len);
  out[4] = h.ttl - 1;
  out[5] = h.hop == 255 ? 255 : h.hop + 1;
  outLen = finish(out, len - 2);
  return true;
}

}  // namespace gh
