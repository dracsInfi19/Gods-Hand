// Gods Hand GATEWAY (node 0) - single-file sketch. Paste into Arduino IDE and upload.
// Board: ESP32 Dev Module.  Library: "LoRa" by Sandeep Mistry (Library Manager).
// Serial: 115200 baud. Prints every valid received packet as "RX <rssi> <snr> <hex>" and
// transmits "TX <hex>" lines sent by the host (ACKs). Same behaviour as the full firmware.
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>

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

// ---------------- radio: must be identical on all four boards ----------------
#define LORA_FREQ_HZ 866E6   // 868 MHz modules: 866E6 (inside India's 865-867 MHz band). 433 MHz modules: 433E6
#define LORA_SF 7
#define LORA_BW 125E3
#define LORA_CR_DENOM 5
#define LORA_SYNC 0x12
#define LORA_TX_DBM 14

// Demo topology: the gateway only accepts packets sent DIRECTLY (hop 0) by the relay (node 3).
// Set to 0 for the first radio test or for a real outdoor deployment.
#define SIMULATE_RANGE 1
static const uint8_t ALLOWED_DIRECT[] = {3};

#define MAX_PACKET 52

static uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Length and CRC check (types: 0 heartbeat 20+4n, 1 SOS 20, 2 ACK 11).
static bool validPacket(const uint8_t* b, size_t len) {
  if (len < 8) return false;
  size_t want;
  if (b[0] == 0) { if (len < 20 || b[17] > 8) return false; want = 20 + 4 * (size_t)b[17]; }
  else if (b[0] == 1) want = 20;
  else if (b[0] == 2) want = 11;
  else return false;
  if (len != want) return false;
  return crc16(b, len - 2) == (uint16_t)(((uint16_t)b[len - 2] << 8) | b[len - 1]);
}

static bool directAllowed(uint8_t src) {
#if SIMULATE_RANGE
  for (size_t i = 0; i < sizeof(ALLOWED_DIRECT); i++) if (ALLOWED_DIRECT[i] == src) return true;
  return false;
#else
  (void)src;
  return true;
#endif
}

// ---------------- transmit queue (ACKs from the host, sent after a short random delay) ----------------
struct TxSlot { bool used; uint32_t due; uint8_t len; uint8_t buf[MAX_PACKET]; };
static TxSlot txq[4];
static uint32_t ledUntil = 0, nextStats = 0, nRx = 0, nBad = 0, nFiltered = 0, nTx = 0;

static void serviceTx() {
  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    if (!txq[i].used || (int32_t)(now - txq[i].due) < 0) continue;
    LoRa.beginPacket();
    LoRa.write(txq[i].buf, txq[i].len);
    LoRa.endPacket();                       // blocks about 60 ms
    txq[i].used = false;
    nTx++;
    return;                                 // one packet per loop pass
  }
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Host -> board:  TX <hex bytes>
static void handleHostLine(const char* s) {
  if (strncmp(s, "TX ", 3) != 0) return;
  uint8_t b[MAX_PACKET];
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
  if (ok && n && validPacket(b, n)) {
    for (int i = 0; i < 4; i++) {
      if (txq[i].used) continue;
      txq[i].used = true; txq[i].due = millis() + random(80, 200); txq[i].len = (uint8_t)n;
      memcpy(txq[i].buf, b, n);
      Serial.printf("# TX queued type=%u\n", b[0]);
      return;
    }
  }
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

static void pollRadio() {
  int n = LoRa.parsePacket();
  if (n <= 0) return;
  uint8_t buf[MAX_PACKET];
  size_t len = 0;
  while (LoRa.available()) {
    int c = LoRa.read();
    if (len < sizeof(buf)) buf[len++] = (uint8_t)c;
  }
  if (n > (int)sizeof(buf) || !validPacket(buf, len)) { nBad++; return; }
  if (buf[1] == 0) return;                                   // our own ACK echoed back by the relay
  if (buf[5] == 0 && !directAllowed(buf[1])) { nFiltered++; return; }
  nRx++;
  Serial.printf("RX %.0f %.2f ", (float)LoRa.packetRssi(), LoRa.packetSnr());
  for (size_t i = 0; i < len; i++) Serial.printf("%02X", buf[i]);
  Serial.println();
  ledUntil = millis() + 30;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  randomSeed(micros());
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
  Serial.printf("# Gods Hand node 0, role GATEWAY, %.1f MHz SF%d, range simulation %s\n",
                LORA_FREQ_HZ / 1e6, LORA_SF, SIMULATE_RANGE ? "ON" : "OFF");
  nextStats = millis() + 10000;
}

void loop() {
  pollRadio();
  serviceTx();
  serviceHostSerial();
  digitalWrite(LED_PIN, (int32_t)(ledUntil - millis()) > 0 ? HIGH : LOW);
  if ((int32_t)(millis() - nextStats) >= 0) {
    nextStats = millis() + 10000;
    Serial.printf("# stats rx=%lu bad=%lu filtered=%lu tx=%lu\n", (unsigned long)nRx, (unsigned long)nBad,
                  (unsigned long)nFiltered, (unsigned long)nTx);
  }
}
