// Gods Hand SOS NODE - single-file sketch (SOS node 1 or 2). Paste into Arduino IDE and upload.
// Board: ESP32 Dev Module.  Library: "LoRa" by Sandeep Mistry (Library Manager).
// SOS button (GPIO 32 to GND): short press = send SOS, hold 2 s = cancel.
// KIND button (GPIO 33 to GND): cycles medical / trapped / supplies.
// The SOS is stored and re-sent until the gateway ACK arrives. Serial 115200: s = SOS, c = cancel, k = kind, ? = status.
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <math.h>

// =============== CHANGE THIS PER BOARD: 1 for SOS node 1, 2 for SOS node 2 ===============
#ifndef NODE_ID
#define NODE_ID 1
#endif

// ---------------- wiring: generic ESP32 DevKit + SX127x module ----------------
#define LORA_SCK 18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS 5
#define LORA_RST 14
#define LORA_DIO0 26
#define LED_PIN 2
// TTGO LoRa32 V2.1 / T3 V1.6.1:  SCK 5, MISO 19, MOSI 27, SS 18, RST 23, DIO0 26, LED 25
// Heltec WiFi LoRa 32 V2:        SCK 5, MISO 19, MOSI 27, SS 18, RST 14, DIO0 26, LED 25
#define BTN_SOS_PIN 32
#define BTN_KIND_PIN 33
#define LONG_PRESS_MS 2000

// ---------------- radio: must be identical on all four boards ----------------
#ifndef LORA_FREQ_HZ
#define LORA_FREQ_HZ 866E6   // 868 MHz modules: 866E6 (inside India's 865-867 MHz band). 433 MHz modules: 433E6
#endif
#define LORA_SF 7
#define LORA_BW 125E3
#define LORA_CR_DENOM 5
#define LORA_SYNC 0x12
#define LORA_TX_DBM 14

// ---------------- timing (HB_PERIOD_MS must equal the server's --hb-period x 1000) ----------------
#ifndef HB_PERIOD_MS
#define HB_PERIOD_MS 5000UL
#endif
#ifndef SOS_RETRY_MS
#define SOS_RETRY_MS 8000UL
#endif
#define NEIGHBOR_TIMEOUT_MS (3 * HB_PERIOD_MS)
#define DEFAULT_TTL 8

// ---------------- demo topology: this node only accepts packets sent DIRECTLY by the relay (node 3) ----------------
#ifndef SIMULATE_RANGE
#define SIMULATE_RANGE 1     // set 0 for the first radio test or a real outdoor deployment
#endif
static const uint8_t ALLOWED_DIRECT[] = {3};

// ---------------- position (no GPS module: fixed coordinates, degrees x 1,000,000) and SOS content ----------------
#if NODE_ID == 1
  #define NODE_LAT_E6 10000989L
  #define NODE_LON_E6 76305114L
  #define SOS_KIND 0         // 0 medical, 1 trapped, 2 supplies
  #define SOS_FLAGS 0x04     // child 0x04, elderly 0x08, injured 0x10
  #define SOS_MOTION 1       // 0 moving, 1 still, 2 dropped
#elif NODE_ID == 2
  #define NODE_LAT_E6 9998741L
  #define NODE_LON_E6 76305205L
  #define SOS_KIND 1
  #define SOS_FLAGS 0
  #define SOS_MOTION 0
#else
  #error "NODE_ID must be 1 or 2 for an SOS node"
#endif
#define FIX_HDOP10 12
#define FIX_SATS 9
#define BATT_PCT 100

// ======================================================================
// Packet format (docs/PACKET_FORMAT.md): big-endian, CRC16-CCITT-FALSE at the end
// ======================================================================
#define MAX_PACKET 52
#define MAX_NEIGHBORS 8
struct NeighborEntry { uint8_t id, rssiNeg; int8_t snr4; uint8_t delivery; };

static uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}
static void put16(uint8_t* p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
static void put32(uint8_t* p, int32_t v) { uint32_t u = (uint32_t)v; p[0] = u >> 24; p[1] = u >> 16; p[2] = u >> 8; p[3] = u; }
static uint16_t get16(const uint8_t* p) { return ((uint16_t)p[0] << 8) | p[1]; }
static size_t finishPacket(uint8_t* o, size_t n) { put16(o + n, crc16(o, n)); return n + 2; }

// header (6) + battery, lat, lon, hdop, sats (11)
static size_t writeCommon(uint8_t* o, uint8_t type, uint16_t seq) {
  o[0] = type; o[1] = NODE_ID; put16(o + 2, seq); o[4] = DEFAULT_TTL; o[5] = 0;
  o[6] = BATT_PCT; put32(o + 7, NODE_LAT_E6); put32(o + 11, NODE_LON_E6); o[15] = FIX_HDOP10; o[16] = FIX_SATS;
  return 17;
}

static size_t encodeHeartbeat(uint8_t* o, uint16_t seq, const NeighborEntry* nb, uint8_t n) {
  size_t k = writeCommon(o, 0, seq);
  o[k++] = n;
  for (uint8_t i = 0; i < n; i++) { o[k++] = nb[i].id; o[k++] = nb[i].rssiNeg; o[k++] = (uint8_t)nb[i].snr4; o[k++] = nb[i].delivery; }
  return finishPacket(o, k);
}

static size_t encodeSos(uint8_t* o, uint16_t seq, uint8_t kind, bool cancel) {
  size_t k = writeCommon(o, 1, seq);
  o[k++] = (uint8_t)((kind & 0x03) | SOS_FLAGS | ((SOS_MOTION & 0x03) << 5) | (cancel ? 0x80 : 0));
  return finishPacket(o, k);
}

// Length and CRC check (types: 0 heartbeat 20+4n, 1 SOS 20, 2 ACK 11).
static bool validPacket(const uint8_t* b, size_t len) {
  if (len < 8) return false;
  size_t want;
  if (b[0] == 0) { if (len < 20 || b[17] > MAX_NEIGHBORS) return false; want = 20 + 4 * (size_t)b[17]; }
  else if (b[0] == 1) want = 20;
  else if (b[0] == 2) want = 11;
  else return false;
  if (len != want) return false;
  return crc16(b, len - 2) == get16(b + len - 2);
}

// ======================================================================
// Links to nodes heard directly (hop 0): smoothed RSSI/SNR + delivery ratio from sequence gaps
// ======================================================================
struct Link { bool used = false; uint8_t id = 0; float rssi = 0, snr = 0, rx = 1, expected = 1; uint16_t lastSeq = 0; uint32_t lastHeard = 0; };
static Link links[MAX_NEIGHBORS];

static void linkUpdate(uint8_t id, float rssi, float snr, uint16_t seq, uint32_t now) {
  Link* l = nullptr;
  for (int i = 0; i < MAX_NEIGHBORS; i++) if (links[i].used && links[i].id == id) l = &links[i];
  if (!l) {
    for (int i = 0; i < MAX_NEIGHBORS; i++) if (!links[i].used) { l = &links[i]; break; }
    if (!l) return;
    *l = Link();
    l->used = true; l->id = id; l->rssi = rssi; l->snr = snr; l->lastSeq = seq; l->lastHeard = now;
    return;
  }
  l->rssi += 0.3f * (rssi - l->rssi);
  l->snr += 0.3f * (snr - l->snr);
  l->lastHeard = now;
  uint16_t gap = (uint16_t)(seq - l->lastSeq);
  if (gap == 0) return;                      // retransmission
  if (gap > 100) gap = 1;                    // restart or long outage
  l->rx = l->rx * 0.9f + 1.0f;
  l->expected = l->expected * 0.9f + gap;
  l->lastSeq = seq;
}

static long clampL(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }

static uint8_t exportLinks(NeighborEntry* out, uint32_t now) {
  uint8_t n = 0;
  for (int id = 0; id < 256 && n < MAX_NEIGHBORS; id++)
    for (int i = 0; i < MAX_NEIGHBORS; i++) {
      const Link& l = links[i];
      if (!l.used || l.id != id || (uint32_t)(now - l.lastHeard) > NEIGHBOR_TIMEOUT_MS) continue;
      float r = l.rx / l.expected; if (r > 1.0f) r = 1.0f;
      out[n].id = l.id;
      out[n].rssiNeg = (uint8_t)clampL(lroundf(-l.rssi), 0, 255);
      out[n].snr4 = (int8_t)clampL(lroundf(l.snr * 4.0f), -128, 127);
      out[n].delivery = (uint8_t)clampL(lroundf(r * 100.0f), 0, 100);
      n++;
      break;
    }
  return n;
}

// ======================================================================
// State
// ======================================================================
static uint16_t txSeq;                       // one counter for all packet types; a retry reuses its value
static uint32_t nextHb = 0, nextStats = 0, nRx = 0, nBad = 0, nFiltered = 0, nTx = 0;

static uint8_t curKind = SOS_KIND;
static const char* const KIND_NAMES[] = {"medical", "trapped", "supplies"};
static struct { bool active = false; uint16_t seq = 0, tries = 0; uint8_t len = 0, buf[MAX_PACKET]; uint32_t nextTry = 0; } pending;

// LED: short flash = packet sent, 2 Hz blink = SOS stored and waiting for ACK, solid 1.5 s = ACK received
static uint32_t ledSolidUntil = 0, ledFlashUntil = 0, ledBlinkNext = 0;
static uint8_t ledBlinksLeft = 0;
static bool ledBlinkState = false;
static void ledBlink(uint8_t n) { ledBlinksLeft = n * 2; ledBlinkNext = millis(); ledBlinkState = false; }

// Transmit queue (small random delays avoid collisions)
struct TxSlot { bool used; uint32_t due; uint8_t len; uint8_t buf[MAX_PACKET]; };
static TxSlot txq[4];

static void queueTx(const uint8_t* b, size_t len, uint32_t delayMs) {
  for (int i = 0; i < 4; i++) {
    if (txq[i].used) continue;
    txq[i].used = true; txq[i].due = millis() + delayMs; txq[i].len = (uint8_t)len;
    memcpy(txq[i].buf, b, len);
    return;
  }
}

static void serviceTx() {
  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    if (!txq[i].used || (int32_t)(now - txq[i].due) < 0) continue;
    LoRa.beginPacket();
    LoRa.write(txq[i].buf, txq[i].len);
    LoRa.endPacket();                        // blocks about 60 ms
    txq[i].used = false;
    nTx++;
    ledFlashUntil = millis() + 30;
    return;
  }
}

// ======================================================================
// SOS, heartbeat, radio
// ======================================================================
static void triggerSos(bool cancel) {
  pending.seq = ++txSeq;
  pending.len = (uint8_t)encodeSos(pending.buf, pending.seq, curKind, cancel);
  pending.active = true; pending.tries = 1;
  pending.nextTry = millis() + SOS_RETRY_MS + random(0, 1000);
  queueTx(pending.buf, pending.len, random(0, 100));
  Serial.printf("# %s sent: seq=%u kind=%s (retrying every %lu s until ACK)\n", cancel ? "CANCEL" : "SOS",
                pending.seq, KIND_NAMES[curKind], (unsigned long)(SOS_RETRY_MS / 1000));
}

static void serviceSos() {
  if (!pending.active || (int32_t)(millis() - pending.nextTry) < 0) return;
  queueTx(pending.buf, pending.len, random(0, 100));       // identical bytes: same seq = retry
  pending.tries++;
  pending.nextTry = millis() + SOS_RETRY_MS + random(0, 1000);
  Serial.printf("# retry seq=%u (try %u)\n", pending.seq, pending.tries);
}

static void serviceHeartbeat() {
  uint32_t now = millis();
  if ((int32_t)(now - nextHb) < 0) return;
  nextHb = now + HB_PERIOD_MS + random(0, HB_PERIOD_MS / 5) - HB_PERIOD_MS / 10;
  NeighborEntry nb[MAX_NEIGHBORS];
  uint8_t n = exportLinks(nb, now);
  uint8_t buf[MAX_PACKET];
  size_t len = encodeHeartbeat(buf, ++txSeq, nb, n);
  queueTx(buf, len, random(0, 100));
}

static bool directAllowed(uint8_t id) {
#if SIMULATE_RANGE
  for (size_t i = 0; i < sizeof(ALLOWED_DIRECT); i++) if (ALLOWED_DIRECT[i] == id) return true;
  return false;
#else
  (void)id;
  return true;
#endif
}

static void onPacket(const uint8_t* b, size_t len, float rssi, float snr) {
  if (!validPacket(b, len)) { nBad++; return; }
  uint8_t src = b[1], hop = b[5];
  if (src == NODE_ID) return;                                // our own packet echoed back by the relay
  if (hop == 0 && !directAllowed(src)) { nFiltered++; return; }
  nRx++;
  if (hop == 0) linkUpdate(src, rssi, snr, get16(b + 2), millis());
  if (b[0] == 2 && b[6] == NODE_ID && pending.active && get16(b + 7) == pending.seq) {    // ACK for our SOS
    pending.active = false;
    ledSolidUntil = millis() + 1500;
    Serial.printf("# ACK received for seq=%u after %u tries\n", pending.seq, pending.tries);
  }
}

static void pollRadio() {
  int n = LoRa.parsePacket();
  if (n <= 0) return;
  uint8_t buf[MAX_PACKET];
  size_t len = 0;
  while (LoRa.available()) { int c = LoRa.read(); if (len < sizeof(buf)) buf[len++] = (uint8_t)c; }
  if (n > (int)sizeof(buf)) { nBad++; return; }
  onPacket(buf, len, (float)LoRa.packetRssi(), LoRa.packetSnr());
}

// ======================================================================
// Inputs, status
// ======================================================================
static void serviceButtons() {
  uint32_t now = millis();
  static bool sosDown = false, longDone = false;
  static uint32_t downAt = 0;
  bool pressed = digitalRead(BTN_SOS_PIN) == LOW;
  if (pressed && !sosDown) { sosDown = true; longDone = false; downAt = now; }
  else if (pressed && sosDown && !longDone && now - downAt >= LONG_PRESS_MS) { longDone = true; triggerSos(true); }
  else if (!pressed && sosDown) { sosDown = false; if (!longDone && now - downAt >= 30) triggerSos(false); }
  static bool kindDown = false;
  static uint32_t kindAt = 0;
  bool kp = digitalRead(BTN_KIND_PIN) == LOW;
  if (kp && !kindDown && now - kindAt > 200) {
    kindDown = true; kindAt = now;
    curKind = (curKind + 1) % 3;
    ledBlink(curKind + 1);
    Serial.printf("# kind = %s\n", KIND_NAMES[curKind]);
  } else if (!kp) kindDown = false;
}

static void printStatus() {
  Serial.printf("# node %d role SOS | rx=%lu bad=%lu filtered=%lu tx=%lu | kind=%s | SOS %s\n", NODE_ID,
                (unsigned long)nRx, (unsigned long)nBad, (unsigned long)nFiltered, (unsigned long)nTx,
                KIND_NAMES[curKind], pending.active ? "waiting for ACK" : "idle");
  NeighborEntry nb[MAX_NEIGHBORS];
  uint8_t n = exportLinks(nb, millis());
  for (uint8_t i = 0; i < n; i++)
    Serial.printf("#   neighbour %u: rssi -%u dBm, snr %.2f dB, delivery %u%%\n", nb[i].id, nb[i].rssiNeg, nb[i].snr4 / 4.0f, nb[i].delivery);
}

static void serviceSerialCmd() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 's') triggerSos(false);
    else if (c == 'c') triggerSos(true);
    else if (c == 'k') { curKind = (curKind + 1) % 3; ledBlink(curKind + 1); Serial.printf("# kind = %s\n", KIND_NAMES[curKind]); }
    else if (c == '?') printStatus();
  }
}

// ======================================================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_SOS_PIN, INPUT_PULLUP);
  pinMode(BTN_KIND_PIN, INPUT_PULLUP);
  randomSeed(micros());
  txSeq = (uint16_t)random(1, 30000);        // random start: a rebooted node never reuses a recent seq

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ_HZ)) {
    while (true) {
      Serial.println("# LoRa init FAILED: check wiring, 3.3 V supply and the frequency");
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(500);
    }
  }
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();
  LoRa.setTxPower(LORA_TX_DBM);
  Serial.printf("# Gods Hand node %d, role SOS, %.1f MHz SF%d, range simulation %s\n", NODE_ID,
                LORA_FREQ_HZ / 1e6, LORA_SF, SIMULATE_RANGE ? "ON" : "OFF");
  nextHb = millis() + 1000 + random(0, 1000);
  nextStats = millis() + 10000;
}

void loop() {
  pollRadio();
  serviceTx();
  serviceHeartbeat();
  serviceSerialCmd();
  serviceButtons();
  serviceSos();

  uint32_t now = millis();
  bool on = false;
  if (ledBlinksLeft) {
    if ((int32_t)(now - ledBlinkNext) >= 0) { ledBlinkState = !ledBlinkState; ledBlinksLeft--; ledBlinkNext = now + 180; }
    on = ledBlinkState;
  } else if ((int32_t)(ledSolidUntil - now) > 0 || (int32_t)(ledFlashUntil - now) > 0) {
    on = true;
  } else if (pending.active) {
    on = ((now / 250) & 1) != 0;
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);

  if ((int32_t)(now - nextStats) >= 0) { nextStats = now + 10000; printStatus(); }
}
