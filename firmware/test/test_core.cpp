// Host-side tests for packet.h and mesh.h. Build: g++ -std=c++11 -I../gods_hand_node test_core.cpp
#include <stdio.h>
#include <string>
#include "mesh.h"
using namespace gh;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static std::string hex(const uint8_t* b, size_t n) {
  std::string s; char t[4];
  for (size_t i = 0; i < n; i++) { snprintf(t, sizeof t, i ? " %02X" : "%02X", b[i]); s += t; }
  return s;
}

int main() {
  uint8_t b[MAX_PACKET];
  CHECK(crc16((const uint8_t*)"123456789", 9) == 0x29B1);

  // --- reference vectors from docs/PACKET_FORMAT.md (same bytes as tests/test_packet.py)
  size_t n = encodeHeartbeat(b, 3, 300, 8, 0, 76, 15855432, 74512345, 12, 9, nullptr, 0);
  CHECK(hex(b, n) == "00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 00 F6 71");
  NeighborEntry nb[2] = {{1, 87, 30, 95}, {2, 102, (int8_t)-13, 80}};
  n = encodeHeartbeat(b, 3, 300, 8, 0, 76, 15855432, 74512345, 12, 9, nb, 2);
  CHECK(hex(b, n) == "00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 02 01 57 1E 5F 02 66 F3 50 B1 09");
  uint8_t info = packInfo(KIND_TRAPPED, FLAG_CHILD | FLAG_INJURED, MOTION_STILL, false);
  CHECK(info == 0x35);
  n = encodeSos(b, 5, 42, 8, 0, 76, 15855432, 74512345, 12, 9, info);
  CHECK(hex(b, n) == "01 05 00 2A 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 7C B5");
  uint8_t sos[MAX_PACKET]; size_t sosLen = n; memcpy(sos, b, n);
  n = encodeAck(b, 5, 42, 7, 8);
  CHECK(hex(b, n) == "02 00 00 07 08 00 05 00 2A 7A A1");

  // --- validate
  Header h;
  CHECK(validate(b, n, h) && h.type == TYPE_ACK && h.src == 0 && h.seq == 7 && h.ttl == 8 && h.hop == 0);
  CHECK(validate(sos, sosLen, h) && h.src == 5 && h.seq == 42);
  uint8_t bad[MAX_PACKET]; memcpy(bad, sos, sosLen);
  for (size_t i = 0; i < sosLen; i++) { bad[i] ^= 1; CHECK(!validate(bad, sosLen, h)); bad[i] ^= 1; }
  CHECK(!validate(sos, sosLen - 1, h));
  CHECK(!validate(sos, 3, h));
  CHECK(packInfo(KIND_MEDICAL, 0, MOTION_MOVING, true) == 0x80);
  CHECK(packInfo(KIND_SUPPLIES, FLAG_ELDERLY, MOTION_DROPPED, false) == (0x02 | 0x08 | 0x40));

  // --- relay: must equal Python relay_forward() of the SOS vector
  uint8_t out[MAX_PACKET]; size_t outLen = 0;
  CHECK(relayForward(sos, sosLen, out, outLen));
  CHECK(hex(out, outLen) == "01 05 00 2A 07 01 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 A2 BB");
  uint8_t t0[MAX_PACKET]; size_t t0n = encodeSos(t0, 5, 42, 0, 0, 76, 1, 1, 12, 9, info);
  CHECK(!relayForward(t0, t0n, out, outLen));                       // ttl 0 dropped
  uint8_t full[MAX_PACKET]; size_t fn = encodeSos(full, 5, 42, 8, 255, 76, 1, 1, 12, 9, info);
  CHECK(relayForward(full, fn, out, outLen) && out[5] == 255);      // hop saturates
  int hops = 0; uint8_t cur[MAX_PACKET], nxt[MAX_PACKET]; size_t cl = 0, nl = 0;
  cl = encodeSos(cur, 5, 42, 4, 0, 76, 1, 1, 12, 9, info);
  while (relayForward(cur, cl, nxt, nl)) { hops++; memcpy(cur, nxt, nl); cl = nl; }
  CHECK(hops == 4);

  // --- heartbeat with 8 neighbours validates; 9 does not
  NeighborEntry many[8]; for (int i = 0; i < 8; i++) many[i] = {(uint8_t)(i + 1), 90, 20, 100};
  n = encodeHeartbeat(b, 3, 1, 8, 0, 76, 1, 1, 12, 9, many, 8);
  CHECK(n == 52 && validate(b, n, h));
  b[17] = 9; put16(b + n - 2, crc16(b, n - 2)); CHECK(!validate(b, n, h));

  // --- duplicate cache: window expiry lets a retransmission through
  DupCache d;
  CHECK(!d.seen(5, 42, 1000, 4000));
  CHECK(d.seen(5, 42, 2500, 4000));          // echo inside window
  CHECK(d.seen(5, 42, 4900, 4000));
  CHECK(!d.seen(5, 42, 5100, 4000));         // retry after window
  CHECK(d.seen(5, 42, 6000, 4000));
  CHECK(!d.seen(5, 43, 6000, 4000));
  CHECK(!d.seen(6, 42, 6000, 4000));
  for (int i = 0; i < 100; i++) d.seen(9, (uint16_t)i, 7000 + i, 4000);   // overflow evicts, no crash
  CHECK(!d.seen(5, 42, 100000, 4000));
  CHECK(!d.seen(1, 1, 4294967000u, 4000));   // millis() wrap
  CHECK(d.seen(1, 1, 100, 4000));            // 396 ms later across the wrap

  // --- neighbour table: values must agree with the Python DirectLink model
  NeighborTable t;
  for (uint16_t s = 1; s <= 20; s++) t.update(3, -80, 5, s, s * 1000);
  NeighborEntry e[8];
  CHECK(t.exportEntries(e, 21000, 15000) == 1);
  CHECK(e[0].id == 3 && e[0].rssiNeg == 80 && e[0].snr4 == 20 && e[0].delivery == 100);
  NeighborTable lossy;
  lossy.update(1, -90, 0, 1, 0);
  for (uint16_t s = 3; s < 40; s += 2) lossy.update(1, -90, 0, s, 1000 + s);
  lossy.exportEntries(e, 2000, 15000);
  CHECK(e[0].delivery < 70);
  lossy.update(1, -90, 0, 5000, 3000);       // huge jump: treated as restart
  NeighborTable ex;
  ex.update(2, -100, -3.25f, 1, 0); ex.update(1, -70, 6, 1, 0);
  CHECK(ex.exportEntries(e, 5000, 15000) == 2 && e[0].id == 1 && e[1].id == 2);   // ordered by id
  CHECK(e[1].snr4 == -13);
  CHECK(ex.exportEntries(e, 20000, 15000) == 0);                                  // expired

  printf(fails ? "%d FAILED\n" : "all core tests passed\n", fails);
  return fails ? 1 : 0;
}
