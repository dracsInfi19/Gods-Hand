# Packet Format

Over-the-air format for the LoRa mesh. Reference implementations: `sosmesh/packet.py` (Python) and `firmware/gods_hand_node/packet.h` (C++).

## Conventions

- Byte order: big-endian for all multi-byte fields.
- Every packet ends with a CRC16-CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR) computed over all preceding bytes. Check value: `crc16("123456789") = 0x29B1`.
- Nodes have no real-time clock. The gateway timestamps each packet on arrival.
- Relays forward packets without interpreting the payload; they use only the header.

## Header (6 bytes, all packet types)

| Offset | Field | Bytes | Description |
|---|---|---|---|
| 0 | type | 1 | 0 = heartbeat, 1 = SOS, 2 = ACK |
| 1 | src_id | 1 | Originating node ID (gateway = 0) |
| 2 | seq | 2 | Per-node counter (wraps at 65536). A retransmission reuses the same value |
| 4 | ttl | 1 | Remaining hops. Decremented by each relay; packet dropped at 0 |
| 5 | hop_count | 1 | Hops travelled. Incremented by each relay (saturates at 255) |

## Heartbeat (type 0, 20 + 4n bytes, n = 0..8 neighbours)

| Offset | Field | Bytes | Encoding |
|---|---|---|---|
| 0 | header | 6 | see above |
| 6 | battery | 1 | percent, 0..100 |
| 7 | lat | 4 | int32, degrees x 1,000,000 (resolution about 0.11 m) |
| 11 | lon | 4 | int32, degrees x 1,000,000 |
| 15 | hdop | 1 | HDOP x 10, clamped to 255 |
| 16 | sats | 1 | satellite count |
| 17 | neighbour_count | 1 | n, 0..8 |
| 18 | neighbours | 4 x n | link-stat entries, ordered by node ID (see below) |
| 18 + 4n | crc16 | 2 | |

Neighbour entry (4 bytes). A node lists the nodes it hears **directly** (packets received with `hop_count == 0`), measured on its own radio. This is the input of the gateway's routing graph.

| Byte | Field | Encoding |
|---|---|---|
| 0 | neighbour_id | node ID |
| 1 | rssi | -RSSI in dBm as uint8 (87 means -87 dBm) |
| 2 | snr | SNR x 4 as int8 (0.25 dB steps; range -32..+31.75 dB) |
| 3 | delivery | percent 0..100, from sequence-number gaps of that neighbour's packets |

If more than 8 neighbours are heard, the 8 with the strongest RSSI are sent. A node keeps a single sequence counter shared by all of its packet types; a retransmission reuses the value.

## SOS (type 1, 20 bytes)

Heartbeat layout with one packed byte `info` at offset 17; `crc16` moves to offset 18.

| Bits | Field | Values |
|---|---|---|
| 1:0 | kind | 0 medical, 1 trapped, 2 supplies (3 invalid) |
| 2 | child | flag |
| 3 | elderly | flag |
| 4 | injured | flag |
| 6:5 | motion | 0 moving, 1 still, 2 dropped (3 invalid) |
| 7 | cancel | 1 = cancel the alert identified by (src_id, seq) |

## ACK (type 2, 11 bytes)

| Offset | Field | Bytes | Description |
|---|---|---|---|
| 0 | header | 6 | `src_id` = 0 (gateway) |
| 6 | target_id | 1 | node being acknowledged |
| 7 | acked_seq | 2 | sequence number being acknowledged |
| 9 | crc16 | 2 | |

## Relay procedure

1. Verify length and CRC; drop on failure.
2. Drop if the (`src_id`, `seq`) pair was seen within the duplicate window (4 s in the firmware); otherwise record it. A source retransmission arrives after the window and is forwarded again, so the window must stay shorter than the SOS retry interval.
3. Drop if `ttl == 0`.
4. Set `ttl = ttl - 1`, `hop_count = hop_count + 1`, recompute CRC, retransmit after a short random delay.

Reference models: `relay_forward()` and `DuplicateCache` in `sosmesh/packet.py`; the firmware implements the same in `packet.h` and `mesh.h`.

## Reference test vectors

Heartbeat, no neighbours: node 3, seq 300, ttl 8, hop 0, battery 76, lat 15.855432, lon 74.512345, hdop 1.2, sats 9

```text
00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 00 F6 71
```

Heartbeat with two neighbours: same node and values; neighbour 1 (RSSI -87 dBm, SNR 7.5 dB, delivery 95 %) and neighbour 2 (RSSI -102 dBm, SNR -3.25 dB, delivery 80 %)

```text
00 03 01 2C 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 02 01 57 1E 5F 02 66 F3 50 B1 09
```

SOS: node 5, seq 42, ttl 8, kind trapped, flags child + injured, motion still (info = 0x35), same position and battery

```text
01 05 00 2A 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 7C B5
```

Same SOS after one relay hop (ttl 7, hop 1)

```text
01 05 00 2A 07 01 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 A2 BB
```

ACK: target node 5, acknowledged seq 42, ack seq 7, ttl 8

```text
02 00 00 07 08 00 05 00 2A 7A A1
```

Both the Python (`tests/test_packet.py`) and the firmware (`firmware/test/test_core.cpp`) encoders must reproduce these byte sequences exactly.

## Air time (reference)

At spreading factor 7, 125 kHz bandwidth, coding rate 4/5, 8-symbol preamble, explicit header and payload CRC enabled, a 20-byte packet is on the order of 50 to 60 ms on air; a heartbeat with 8 neighbours (52 bytes) is roughly twice that. Verify with the radio library's time-on-air function once the radio parameters are fixed.
