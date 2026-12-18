// Relay duplicate cache and direct-neighbour link table. Pure C++ (host-testable).
// Mirrors sosmesh/packet.py (DuplicateCache) and sosmesh/bridge.py (DirectLink).
#pragma once
#include <math.h>
#include <stdint.h>
#include "packet.h"

namespace gh {

// (src, seq) cache with an expiry window. A packet is a duplicate only while its entry is
// younger than `windowMs`; a source retransmission (same seq, several seconds later) passes.
class DupCache {
 public:
  static const int N = 32;
  bool seen(uint8_t src, uint16_t seq, uint32_t now, uint32_t windowMs) {
    int freeSlot = -1, oldest = 0;
    for (int i = 0; i < N; i++) {
      if (!e_[i].used) { if (freeSlot < 0) freeSlot = i; continue; }
      if (e_[i].src == src && e_[i].seq == seq) {
        if ((uint32_t)(now - e_[i].t) < windowMs) return true;
        e_[i].t = now;                                     // expired: record again, let it through
        return false;
      }
      if ((uint32_t)(now - e_[i].t) > (uint32_t)(now - e_[oldest].t)) oldest = i;
    }
    int s = freeSlot >= 0 ? freeSlot : oldest;
    e_[s].used = true; e_[s].src = src; e_[s].seq = seq; e_[s].t = now;
    return false;
  }
 private:
  struct E { bool used = false; uint8_t src = 0; uint16_t seq = 0; uint32_t t = 0; } e_[N];
};

// Links to nodes heard directly (hop == 0): smoothed RSSI/SNR and a delivery ratio from
// sequence gaps. Exported as the neighbour list of this node's heartbeat.
class NeighborTable {
 public:
  void update(uint8_t id, float rssi, float snr, uint16_t seq, uint32_t now) {
    Link* l = find(id);
    if (!l) {
      l = alloc();
      if (!l) return;
      *l = Link();
      l->used = true; l->id = id; l->rssi = rssi; l->snr = snr; l->lastSeq = seq; l->lastHeard = now;
      return;
    }
    l->rssi += 0.3f * (rssi - l->rssi);
    l->snr += 0.3f * (snr - l->snr);
    l->lastHeard = now;
    uint16_t gap = (uint16_t)(seq - l->lastSeq);
    if (gap == 0) return;                                  // retransmission
    if (gap > 100) gap = 1;                                // restart or long outage
    l->rx = l->rx * 0.9f + 1.0f;
    l->expected = l->expected * 0.9f + gap;
    l->lastSeq = seq;
  }

  // Fill out[] (ordered by node id) with entries heard within timeoutMs. Returns count.
  uint8_t exportEntries(NeighborEntry* out, uint32_t now, uint32_t timeoutMs) const {
    uint8_t n = 0;
    for (int id = 0; id < 256 && n < MAX_NEIGHBORS; id++) {
      for (int i = 0; i < N; i++) {
        const Link& l = l_[i];
        if (!l.used || l.id != id || (uint32_t)(now - l.lastHeard) > timeoutMs) continue;
        float r = l.rx / l.expected; if (r > 1.0f) r = 1.0f;
        out[n].id = l.id;
        out[n].rssiNeg = clampU8(lroundf(-l.rssi));
        out[n].snr4 = (int8_t)clampI(lroundf(l.snr * 4.0f), -128, 127);
        out[n].delivery = clampU8(lroundf(r * 100.0f));
        if (out[n].delivery > 100) out[n].delivery = 100;
        n++;
        break;
      }
    }
    return n;
  }

 private:
  static const int N = 8;
  struct Link { bool used = false; uint8_t id = 0; float rssi = 0, snr = 0, rx = 1, expected = 1;
                uint16_t lastSeq = 0; uint32_t lastHeard = 0; } l_[N];
  static uint8_t clampU8(long v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v; }
  static long clampI(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }
  Link* find(uint8_t id) { for (int i = 0; i < N; i++) if (l_[i].used && l_[i].id == id) return &l_[i]; return nullptr; }
  Link* alloc() { for (int i = 0; i < N; i++) if (!l_[i].used) return &l_[i]; return nullptr; }
};

}  // namespace gh
