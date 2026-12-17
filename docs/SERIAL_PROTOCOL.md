# Gateway Serial Protocol

Link between the gateway board (ESP32 + LoRa) and the host running `server/app.py`.
Transport: USB serial, 115200 baud, 8N1. ASCII lines terminated by `\n`.

## Board to host

| Line | Meaning |
|---|---|
| `RX <rssi_dbm> <snr_db> <hex>` | One received LoRa packet. `rssi_dbm` and `snr_db` are the radio's measurements for this packet (integers or decimals); `<hex>` is the raw packet bytes, two hex digits per byte, optional spaces |
| `# <text>` | Debug output; ignored by the host |

Example (SOS packet from the reference vectors, received at -87 dBm, SNR 7.5 dB):

```text
RX -87 7.5 01 05 00 2A 08 00 4C 00 F1 EF 48 04 70 F7 D9 0C 09 35 7C B5
```

The board forwards every packet it receives without interpreting it. The host validates the CRC and drops invalid packets. Lines that do not match the format are counted and ignored.

## Host to board

| Line | Meaning |
|---|---|
| `TX <hex>` | Transmit these bytes as one LoRa packet. Used for ACKs (type 2) |

## Gateway link table

The gateway board does not send heartbeats, so the host builds the gateway's own link entries from packets received **directly** (`hop_count == 0` in the header): RSSI and SNR are smoothed per source node, and the delivery ratio is estimated from sequence-number gaps. Packets that arrive through a relay (`hop_count >= 1`) do not update these links.

## Running

```bash
pip install pyserial                                    # live mode only
python -m server.app --serial COM5 --hb-period 10       # real gateway board
python -m server.app --fake --hb-period 5               # same pipeline, simulated radio
python -m server.app                                    # simulator replay (default)
```

`--hb-period` must equal the heartbeat period used by the node firmware. The watchdog marks a node STALE after 3 missed periods and LOST after 10, so a 5 to 10 s period gives visible partition detection within 15 to 30 s.

The node coordinates sent in heartbeats are interpreted relative to the map origin in `sosmesh/gps.py` (`DEFAULT_ORIGIN`). The gateway is assumed to be at the origin for relay-point computation.

## Fake radio scenario (`--fake`)

Nodes 1 and 2 reach only relay node 3; the relay reaches gateway 0. Node 1 presses SOS (with one retry) and node 2 presses SOS; at 7 heartbeat periods the relay fails, cutting off both SOS nodes. The dashboard then shows the partition and the suggested drone relay point.
