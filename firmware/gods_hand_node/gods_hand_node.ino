// Gods Hand node firmware: one sketch, three roles (SOS node, relay, gateway).
// Set the role and ID in config.h. Library needed: "LoRa" by Sandeep Mistry
// (plus "TinyGPSPlus" only if USE_GPS = 1). See firmware/README.md.
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <esp_system.h>
#include "config.h"
#include "packet.h"
#include "mesh.h"
#if USE_GPS
#include <TinyGPSPlus.h>
#endif

static const size_t MAXP = gh::MAX_PACKET;
static const uint8_t ALLOWED_DIRECT[] = {ALLOWED_DIRECT_LIST};

static uint16_t txSeq;                      // one counter for all packet types; a retry reuses its value
static gh::DupCache dupCache;
static gh::NeighborTable nbrTable;
static uint32_t nextHb = 0, nextStats = 0;
static struct { uint32_t rx = 0, bad = 0, filtered = 0, tx = 0, fwd = 0; } st;

// ---------------------------------------------------------------- LED
static uint32_t ledSolidUntil = 0, ledFlashUntil = 0, ledBlinkNext = 0;
static uint8_t ledBlinksLeft = 0;
static bool ledBlinkState = false;

static void ledFlash() { ledFlashUntil = millis() + 30; }
static void ledSolid(uint32_t ms) { ledSolidUntil = millis() + ms; }
static void ledBlink(uint8_t n) { ledBlinksLeft = n * 2; ledBlinkNext = millis(); ledBlinkState = false; }

// ---------------------------------------------------------------- TX queue (jittered, non-blocking)
struct TxSlot { bool used; uint32_t due; uint8_t len; uint8_t buf[gh::MAX_PACKET]; };
static TxSlot txq[8];

static bool queueTx(const uint8_t* b, size_t len, uint32_t delayMs) {
  for (int i = 0; i < 8; i++) {
    if (txq[i].used) continue;
    txq[i].used = true; txq[i].due = millis() + delayMs; txq[i].len = (uint8_t)len;
    memcpy(txq[i].buf, b, len);
    return true;
  }
  return false;
}

static void serviceTx() {
  uint32_t now = millis();
  int pick = -1;
  for (int i = 0; i < 8; i++) {
    if (!txq[i].used || (int32_t)(now - txq[i].due) < 0) continue;
    if (pick < 0 || (int32_t)(txq[i].due - txq[pick].due) < 0) pick = i;
  }
  if (pick < 0) return;
  LoRa.beginPacket();
  LoRa.write(txq[pick].buf, txq[pick].len);
  LoRa.endPacket();                         // blocks until the packet is on air (about 60 ms)
  txq[pick].used = false;
  st.tx++;
  ledFlash();
}

// ---------------------------------------------------------------- sensors
struct Fix { int32_t lat, lon; uint8_t hdop10, sats; };

#if USE_GPS
static TinyGPSPlus gps;
static HardwareSerial GPSSerial(2);
static Fix lastFix = {NODE_LAT_E6, NODE_LON_E6, 250, 0};   // no live fix yet: reported as a bad fix

static void feedGps() {
  while (GPSSerial.available()) gps.encode(GPSSerial.read());
  if (gps.location.isValid() && gps.location.age() < 5000 && gps.hdop.isValid()) {
    long h = lroundf(gps.hdop.hdop() * 10.0f);
    lastFix.lat = (int32_t)lround(gps.location.lat() * 1e6);
    lastFix.lon = (int32_t)lround(gps.location.lng() * 1e6);
    lastFix.hdop10 = h > 255 ? 255 : (uint8_t)h;
    lastFix.sats = (uint8_t)gps.satellites.value();
  }
}
static Fix getFix() { return lastFix; }          // last known fix when the live fix is lost
#else
static Fix getFix() { return {NODE_LAT_E6, NODE_LON_E6, FIX_HDOP10, FIX_SATS}; }
#endif

static uint8_t batteryPct() {
#if BATT_ADC_PIN >= 0
  float v = analogReadMilliVolts(BATT_ADC_PIN) / 1000.0f * BATT_DIVIDER;
  float p = (v - 3.3f) / (4.2f - 3.3f) * 100.0f;
  return p < 0 ? 0 : p > 100 ? 100 : (uint8_t)p;
#else
  return BATT_FIXED_PCT;
#endif
}

// ---------------------------------------------------------------- SOS node state
#if NODE_ROLE == ROLE_SOS
static struct {
  bool active = false, cancel = false;
  uint16_t seq = 0, tries = 0;
  uint8_t len = 0, buf[gh::MAX_PACKET];
  uint32_t nextTry = 0;
} pending;
static uint8_t curKind = SOS_KIND;
static const char* const KIND_NAMES[] = {"medical", "trapped", "supplies"};

static void triggerSos(bool cancel) {
  Fix f = getFix();
  pending.seq = ++txSeq;
  uint8_t info = gh::packInfo(curKind, SOS_FLAGS, SOS_MOTION, cancel);
  pending.len = (uint8_t)gh::encodeSos(pending.buf, NODE_ID, pending.seq, DEFAULT_TTL, 0, batteryPct(),
                                       f.lat, f.lon, f.hdop10, f.sats, info);
  pending.active = true; pending.cancel = cancel; pending.tries = 1;
  pending.nextTry = millis() + SOS_RETRY_MS + random(0, 1000);
  queueTx(pending.buf, pending.len, random(0, 100));
  Serial.printf("# %s sent: seq=%u kind=%s (retrying every %lu s until ACK)\n", cancel ? "CANCEL" : "SOS",
                pending.seq, KIND_NAMES[curKind], (unsigned long)(SOS_RETRY_MS / 1000));
}

static void serviceSos() {
  if (!pending.active || (int32_t)(millis() - pending.nextTry) < 0) return;
  queueTx(pending.buf, pending.len, random(0, 100));          // identical bytes: same seq = retry
  pending.tries++;
  pending.nextTry = millis() + SOS_RETRY_MS + random(0, 1000);
  Serial.printf("# retry seq=%u (try %u)\n", pending.seq, pending.tries);
}

static void serviceButtons() {
  uint32_t now = millis();
  static bool sosDown = false, longDone = false;
  static uint32_t downAt = 0;
  bool pressed = digitalRead(BTN_SOS_PIN) == LOW;
  if (pressed && !sosDown) { sosDown = true; longDone = false; downAt = now; }
  else if (pressed && sosDown && !longDone && now - downAt >= LONG_PRESS_MS) { longDone = true; triggerSos(true); }
  else if (!pressed && sosDown) {
    sosDown = false;
    if (!longDone && now - downAt >= 30) triggerSos(false);
  }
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
#endif

// ---------------------------------------------------------------- packet handling
static bool directAllowed(uint8_t id) {
#if SIMULATE_RANGE
  for (size_t i = 0; i < sizeof(ALLOWED_DIRECT); i++) if (ALLOWED_DIRECT[i] == id) return true;
  return false;
#else
  (void)id;
  return true;
#endif
}

#if NODE_ROLE == ROLE_GATEWAY
static void printRx(const uint8_t* b, size_t len, float rssi, float snr) {
  Serial.printf("RX %.0f %.2f ", rssi, snr);
  for (size_t i = 0; i < len; i++) Serial.printf("%02X", b[i]);
  Serial.println();
}
#endif

static void onPacket(const uint8_t* b, size_t len, float rssi, float snr) {
  gh::Header h;
  if (!gh::validate(b, len, h)) { st.bad++; return; }
  if (h.src == NODE_ID) return;                                // our own packet echoed back by a relay
  if (h.hop == 0 && !directAllowed(h.src)) { st.filtered++; return; }
  st.rx++;
  uint32_t now = millis();

#if NODE_ROLE == ROLE_GATEWAY
  printRx(b, len, rssi, snr);                                  // the host decodes everything
  ledFlash();
  (void)now;
#else
  if (h.hop == 0) nbrTable.update(h.src, rssi, snr, h.seq, now);
#if NODE_ROLE == ROLE_RELAY
  if (!dupCache.seen(h.src, h.seq, now, DEDUP_WINDOW_MS)) {
    uint8_t out[gh::MAX_PACKET];
    size_t ol = 0;
    if (gh::relayForward(b, len, out, ol) && queueTx(out, ol, random(FWD_DELAY_MIN_MS, FWD_DELAY_MAX_MS))) st.fwd++;
  }
#else
  if (h.type == gh::TYPE_ACK && len == gh::ACK_LEN && b[6] == NODE_ID && pending.active && gh::get16(b + 7) == pending.seq) {
    pending.active = false;
    ledSolid(1500);
    Serial.printf("# ACK received for seq=%u after %u tries\n", pending.seq, pending.tries);
  }
#endif
#endif
}

static void pollRadio() {
  int n = LoRa.parsePacket();
  if (n <= 0) return;
  uint8_t buf[gh::MAX_PACKET];
  size_t len = 0;
  while (LoRa.available()) {
    int c = LoRa.read();
    if (len < sizeof(buf)) buf[len++] = (uint8_t)c;
  }
  if (n > (int)sizeof(buf)) { st.bad++; return; }
  onPacket(buf, len, (float)LoRa.packetRssi(), LoRa.packetSnr());
}

// ---------------------------------------------------------------- heartbeat (SOS node and relay)
#if NODE_ROLE != ROLE_GATEWAY
static void serviceHeartbeat() {
  uint32_t now = millis();
  if ((int32_t)(now - nextHb) < 0) return;
  nextHb = now + HB_PERIOD_MS + random(0, HB_PERIOD_MS / 5) - HB_PERIOD_MS / 10;
  gh::NeighborEntry nb[gh::MAX_NEIGHBORS];
  uint8_t n = nbrTable.exportEntries(nb, now, NEIGHBOR_TIMEOUT_MS);
  Fix f = getFix();
  uint8_t buf[gh::MAX_PACKET];
  size_t len = gh::encodeHeartbeat(buf, NODE_ID, ++txSeq, DEFAULT_TTL, 0, batteryPct(), f.lat, f.lon, f.hdop10,
                                   f.sats, nb, n);
  queueTx(buf, len, random(0, 100));
}
#endif

// ---------------------------------------------------------------- serial interface
#if NODE_ROLE == ROLE_GATEWAY
static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Host -> board:  TX <hex bytes>   (a complete, CRC-valid packet to transmit, e.g. an ACK)
static void handleHostLine(const char* s) {
  if (strncmp(s, "TX ", 3) != 0) return;
  uint8_t b[gh::MAX_PACKET];
  size_t n = 0;
  const char* p = s + 3;
  bool ok = true;
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    int hi = hexVal(p[0]), lo = hexVal(p[1]);
    if (hi < 0 || lo < 0 || n >= sizeof(b)) { ok = false; break; }
    b[n++] = (uint8_t)((hi << 4) | lo);
    p += 2;
  }
  gh::Header h;
  if (ok && n && gh::validate(b, n, h) && queueTx(b, n, random(80, 200)))
    Serial.printf("# TX queued type=%u seq=%u\n", h.type, h.seq);
  else
    Serial.println("# TX rejected");
}

static void serviceHostSerial() {
  static char line[160];
  static size_t n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) { line[n] = 0; handleHostLine(line); n = 0; }
    } else if (n < sizeof(line) - 1) line[n++] = c;
    else n = 0;
  }
}
#else
static void printStatus() {
  Serial.printf("# node %d role %s | rx=%lu bad=%lu filtered=%lu tx=%lu fwd=%lu\n", NODE_ID,
                NODE_ROLE == ROLE_SOS ? "SOS" : "RELAY", (unsigned long)st.rx, (unsigned long)st.bad,
                (unsigned long)st.filtered, (unsigned long)st.tx, (unsigned long)st.fwd);
  gh::NeighborEntry nb[gh::MAX_NEIGHBORS];
  uint8_t n = nbrTable.exportEntries(nb, millis(), NEIGHBOR_TIMEOUT_MS);
  for (uint8_t i = 0; i < n; i++)
    Serial.printf("#   neighbour %u: rssi -%u dBm, snr %.2f dB, delivery %u%%\n", nb[i].id, nb[i].rssiNeg,
                  nb[i].snr4 / 4.0f, nb[i].delivery);
}

// Test commands over USB serial: s = SOS, c = cancel, k = next kind, ? = status
static void serviceSerialCmd() {
  while (Serial.available()) {
    int c = Serial.read();
#if NODE_ROLE == ROLE_SOS
    if (c == 's') triggerSos(false);
    else if (c == 'c') triggerSos(true);
    else if (c == 'k') { curKind = (curKind + 1) % 3; ledBlink(curKind + 1); Serial.printf("# kind = %s\n", KIND_NAMES[curKind]); }
#endif
    if (c == '?') printStatus();
  }
}
#endif

// ---------------------------------------------------------------- Arduino entry points
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
#if NODE_ROLE == ROLE_SOS
  pinMode(BTN_SOS_PIN, INPUT_PULLUP);
  pinMode(BTN_KIND_PIN, INPUT_PULLUP);
#endif
  randomSeed(esp_random());
  txSeq = (uint16_t)random(1, 30000);       // random start: a rebooted node never reuses a recent seq

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ_HZ)) {
    Serial.println("# LoRa init FAILED: check wiring, 3.3 V supply and the frequency");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(150); }
  }
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();
  LoRa.setTxPower(LORA_TX_DBM);

#if USE_GPS
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
#endif
  Serial.printf("# Gods Hand node %d, role %s, %.1f MHz SF%d, range simulation %s\n", NODE_ID,
                NODE_ROLE == ROLE_SOS ? "SOS" : NODE_ROLE == ROLE_RELAY ? "RELAY" : "GATEWAY",
                LORA_FREQ_HZ / 1e6, LORA_SF, SIMULATE_RANGE ? "ON" : "OFF");
  nextHb = millis() + 1000 + random(0, 1000);
  nextStats = millis() + 10000;
}

void loop() {
  pollRadio();
  serviceTx();
#if USE_GPS
  feedGps();
#endif
#if NODE_ROLE == ROLE_GATEWAY
  serviceHostSerial();
#else
  serviceHeartbeat();
  serviceSerialCmd();
#endif
#if NODE_ROLE == ROLE_SOS
  serviceButtons();
  serviceSos();
#endif

  // LED: blink pattern > solid > flash > (SOS pending: 2 Hz blink)
  uint32_t now = millis();
  bool on = false;
  if (ledBlinksLeft) {
    if ((int32_t)(now - ledBlinkNext) >= 0) { ledBlinkState = !ledBlinkState; ledBlinksLeft--; ledBlinkNext = now + 180; }
    on = ledBlinkState;
  } else if ((int32_t)(ledSolidUntil - now) > 0 || (int32_t)(ledFlashUntil - now) > 0) {
    on = true;
#if NODE_ROLE == ROLE_SOS
  } else if (pending.active) {
    on = ((now / 250) & 1) != 0;
#endif
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);

#if NODE_ROLE != ROLE_GATEWAY
  if ((int32_t)(now - nextStats) >= 0) { nextStats = now + 10000; printStatus(); }
#endif
}
