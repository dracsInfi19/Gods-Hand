# Gods Hand node firmware (ESP32 + LoRa)

One sketch, three roles. The role and node ID are set in `gods_hand_node/config.h`.

| Board | Role | `NODE_ROLE` | `NODE_ID` | Connected to |
|---|---|---|---|---|
| A | SOS node | `ROLE_SOS` | 1 | button, LED, power bank |
| B | SOS node | `ROLE_SOS` | 2 | button, LED, power bank |
| C | Relay | `ROLE_RELAY` | 3 | power bank |
| D | Gateway | `ROLE_GATEWAY` | 0 | laptop over USB (runs `server/app.py`) |

Packet layout: `docs/PACKET_FORMAT.md`. Serial protocol of the gateway board: `docs/SERIAL_PROTOCOL.md`.

## What the firmware does

- **SOS node:** heartbeat every `HB_PERIOD_MS` (position, battery, measured neighbour links). Button press sends an SOS (kind, flags, motion, position, battery). The SOS is stored and re-sent every `SOS_RETRY_MS` until the gateway ACK arrives (store-and-forward). A long press sends a cancel.
- **Relay:** forwards every valid packet once (TTL decrement, duplicate window), sends its own heartbeat with its neighbour table.
- **Gateway:** prints every valid received packet to USB serial as `RX <rssi> <snr> <hex>` and transmits `TX <hex>` lines from the host (ACKs).
- **Range simulation:** the boards sit on one desk, so `SIMULATE_RANGE` makes each board ignore packets sent directly by nodes outside its allowed list. This reproduces `SOS 1, SOS 2 - relay - gateway`. Switching the relay off then creates a real partition. Set it to 0 for a real outdoor deployment.

## Hardware needed

4 x ESP32 board with a LoRa radio (SX1276 or SX1278), 4 x antenna (see below), 2 x push button, jumper wires, USB cables, 3 x power bank (or USB power), optional 4 x 100 uF capacitor.

## Wiring

### Generic ESP32 DevKit + SX127x module (`BOARD_GENERIC_DEVKIT`, the default)

| SX127x module pin | ESP32 pin | Notes |
|---|---|---|
| 3.3V | 3V3 | 3.3 V only; the module is not 5 V tolerant |
| GND | GND | |
| SCK | GPIO 18 | VSPI clock |
| MISO | GPIO 19 | |
| MOSI | GPIO 23 | |
| NSS / CS | GPIO 5 | |
| RST | GPIO 14 | |
| DIO0 | GPIO 26 | |
| ANT | antenna | attach before powering |

Add a 100 uF capacitor across the module's 3.3V and GND, close to the module. Transmit bursts draw over 100 mA and cause resets or failed transmissions on weak supplies. Bare RA-02 modules have a 2 mm pin pitch and need an adapter board.

### Integrated boards

- **LilyGO TTGO LoRa32 V2.1 / T3 V1.6.1** (`-DBOARD=BOARD_TTGO_LORA32`): the radio is built in, no radio wiring. Pins used: SCK 5, MISO 19, MOSI 27, NSS 18, RST 23, DIO0 26, LED 25. (LoRa32 V1.0 uses RST 14: change `LORA_RST`.)
- **Heltec WiFi LoRa 32 V2** (`-DBOARD=BOARD_HELTEC_V2`): SCK 5, MISO 19, MOSI 27, NSS 18, RST 14, DIO0 26, LED 25.

These presets come from the manufacturers' published pinouts. Compare them with the pinout sheet of your exact board revision before first power-up. If your board is different, change the `LORA_*` and `LED_PIN` values in SECTION 2 of `config.h`.

### SOS node extras (boards A and B only)

| Part | Connection |
|---|---|
| SOS button | GPIO 32 to GND (internal pull-up) |
| KIND button | GPIO 33 to GND (internal pull-up) |
| LED | onboard LED (GPIO 2 on DevKit, GPIO 25 on TTGO/Heltec); optional external LED: GPIO through 220 ohm to LED anode, cathode to GND |

### Optional

- **Battery level:** LiPo + to a 100k/100k divider, midpoint to GPIO 34, other end to GND; set `BATT_ADC_PIN 34`. Without it the node reports `BATT_FIXED_PCT`.
- **GPS (NEO-6M etc.):** GPS TX to GPIO 16, GPS RX to GPIO 17, VCC 3.3 V (or 5 V per module), GND; set `USE_GPS 1` and install the TinyGPSPlus library. Indoors there is no fix, so keep `USE_GPS 0` for bench demos: the nodes then report the fixed coordinates of SECTION 5.

## Antennas, power and legal

- **Never transmit without an antenna.** Use the antenna that matches the module band. A quarter-wave wire is about 8.6 cm for 866 MHz and 17.3 cm for 433 MHz.
- Set `LORA_FREQ_HZ` to your module's band and to a frequency that is legal where you operate. `866E6` is inside India's 865-867 MHz licence-free band and suits 868 MHz modules; use `433E6` for 433 MHz modules. All four boards must use identical radio settings.
- Boards a few centimetres apart can overload each other's receivers. Keep them at least 1 to 2 m apart, or lower the power with `-DLORA_TX_DBM=5`.

## Software setup

1. Install Arduino IDE 2.x and the **esp32 by Espressif Systems** board package.
2. Library Manager: install **LoRa** by Sandeep Mistry (supports SX1276/77/78/79 radios). Install **TinyGPSPlus** only if you set `USE_GPS 1`.
3. Open `firmware/gods_hand_node/gods_hand_node.ino` (the four files in that folder belong together).
4. Board: **ESP32 Dev Module** (generic), or the matching TTGO/Heltec entry.

## Flash the four boards

For each board: edit SECTION 1 of `config.h` (role and ID, table above), choose `BOARD` in SECTION 2, upload, open the Serial Monitor at 115200 baud. Expected first line, for example:

```text
# Gods Hand node 3, role RELAY, 866.0 MHz SF7, range simulation ON
```

`# LoRa init FAILED` means wiring, supply or the module type is wrong (see Troubleshooting).

## Bring-up, in this order

1. **Gateway alone.** Flash board D. Serial Monitor shows the banner.
2. **Check the radio link.** Flash board A (SOS node 1) and temporarily build both A and D with `-DSIMULATE_RANGE=0` (or set it to 0 in `config.h`). The gateway board must now print `RX ...` lines for node 1's heartbeats every few seconds. Then set `SIMULATE_RANGE` back to 1 and re-flash: the gateway now ignores node 1's direct packets, which is the intended demo topology.
3. **Add the relay.** The gateway now prints `RX` lines for the relay's own heartbeats (hop 0) and for forwarded node heartbeats (hop 1).
4. **Run the server** (close the Serial Monitor first, the port can only be opened once):
   ```bash
   pip install pyserial
   python -m server.app --serial COM5 --hb-period 5
   ```
   Open `http://localhost:8000`. Nodes 1, 2 and 3 turn ACTIVE within about 10 s, with routes `1-3-0` and `2-3-0`.
5. **Press SOS** on node 1 (or send `s` in its Serial Monitor). The incident appears on the dashboard, the node LED stops blinking and stays on for 1.5 s when the ACK arrives.

## Demo script (partition and store-and-forward)

1. Normal operation: both SOS nodes and the relay ACTIVE; press SOS on node 1 and show it ranked on the dashboard.
2. Unplug the relay (simulated flood damage). After about 3 heartbeat periods the nodes turn STALE; the dashboard shows the cut-off nodes and the suggested drone relay point.
3. Press SOS on node 2. Its LED blinks (SOS stored, not acknowledged); the dashboard does not show it.
4. Plug the relay back in (this stands for the drone bridging the gap). Within one retry interval the stored SOS is delivered, the dashboard shows it and node 2's LED confirms the ACK.

## Controls and indicators

| SOS node input | Action |
|---|---|
| SOS button, short press | send SOS |
| SOS button, hold 2 s | cancel SOS |
| KIND button | cycle medical / trapped / supplies (LED blinks 1, 2 or 3 times) |
| Serial `s`, `c`, `k`, `?` | SOS, cancel, next kind, status (all roles except the gateway use `?`) |

LED: short flash = packet sent; slow blink (2 Hz) = SOS stored and waiting for ACK; solid 1.5 s = ACK received. A relay or SOS node prints a status line (`# node ... rx= bad= filtered= tx= fwd=` plus its neighbour table) every 10 s.

## Settings that must match

- `HB_PERIOD_MS` on the nodes = `--hb-period` x 1000 on the server (default 5000 ms and 5 s). A mismatch makes nodes flicker between ACTIVE and STALE.
- Radio settings (frequency, SF, bandwidth, sync word) identical on all four boards.
- `DEDUP_WINDOW_MS` must stay below `SOS_RETRY_MS`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `LoRa init FAILED` | Wrong pins, module not powered from 3.3 V, loose MISO/MOSI, or module not on the SPI bus |
| No `RX` lines on the gateway | Range simulation hides the sender (expected for nodes 1 and 2); mismatched frequency, SF or sync word; no antenna; wrong role or ID |
| Gateway sees packets, dashboard empty | Serial Monitor still open on that port; wrong `--serial` port; `# TX rejected` lines mean the host sent an invalid ACK |
| Many `bad` packets in the status line | Boards too close (receiver overload), supply too weak, missing antenna |
| SOS never ACKed | Server not running, relay off, or ACK blocked by range lists |
| Nodes flicker STALE/ACTIVE | `HB_PERIOD_MS` and `--hb-period` differ |

## Tests run on a PC (no hardware)

```bash
sh firmware/test/run_tests.sh      # needs g++ and Python 3
```

- Core unit tests: packet encoder, CRC, relay step, duplicate window, neighbour table; the firmware produces exactly the byte sequences of `docs/PACKET_FORMAT.md`.
- Build matrix: 4 roles x 3 board presets x GPS on/off compile without warnings (with a mocked Arduino and LoRa API).
- End-to-end: the real sketch runs as four processes over a simulated radio and feeds the Python bridge. It checks routes, range simulation, SOS delivery and ACK, retransmission without double counting, relay failure and partition detection, store-and-forward delivery after the relay returns, and cancel.

Not covered by these tests (needs real boards): SPI wiring, the LoRa library on your exact module, real radio range, collisions and packet loss, battery sensing and GPS.
