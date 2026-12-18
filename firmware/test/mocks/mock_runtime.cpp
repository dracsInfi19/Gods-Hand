// Host runtime: time, random, serial on stdin/stdout, and a UDP "air" shared by node processes.
// Environment: GH_PORT = own UDP port, GH_PEERS = comma separated ports of the other nodes.
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include <vector>
#include "Arduino.h"
#include "LoRa.h"
#include "SPI.h"
#include "esp_system.h"

SerialMock Serial;
SPIClass SPI;
LoRaClass LoRa;

uint32_t millis() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint32_t)(ts.tv_sec * 1000UL + ts.tv_nsec / 1000000UL);
}
void delay(uint32_t ms) { usleep(ms * 1000); }
long random(long max) { return max <= 0 ? 0 : rand() % max; }
long random(long min, long max) { return max <= min ? min : min + rand() % (max - min); }
void randomSeed(unsigned long s) { srand((unsigned)s); }
uint32_t esp_random() { return (uint32_t)rand() ^ ((uint32_t)getpid() << 8); }
void pinMode(uint8_t, uint8_t) {}
int digitalRead(uint8_t) { return HIGH; }
void digitalWrite(uint8_t, uint8_t) {}
uint32_t analogReadMilliVolts(uint8_t) { return 1800; }

int SerialMock::available() {
  struct pollfd p = {0, POLLIN, 0};
  return poll(&p, 1, 0) > 0 && (p.revents & POLLIN) ? 1 : 0;
}
int SerialMock::read() {
  unsigned char c;
  return ::read(0, &c, 1) == 1 ? c : -1;
}
void SerialMock::print(const char* s) { fputs(s, stdout); fflush(stdout); }
void SerialMock::println(const char* s) { fputs(s, stdout); fputc('\n', stdout); fflush(stdout); }
int SerialMock::printf(const char* fmt, ...) {
  va_list a; va_start(a, fmt);
  int n = vprintf(fmt, a);
  va_end(a);
  fflush(stdout);
  return n;
}

static int sock = -1;
static std::vector<int> peers;
static uint8_t txBuf[256]; static size_t txLen = 0;
static uint8_t rxBuf[256]; static int rxLen = 0, rxPos = 0;

int LoRaClass::begin(long) {
  const char* port = getenv("GH_PORT");
  const char* pe = getenv("GH_PEERS");
  sock = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a = {}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port = htons(port ? atoi(port) : 0);
  if (bind(sock, (sockaddr*)&a, sizeof a) != 0) return 0;
  fcntl(sock, F_SETFL, O_NONBLOCK);
  for (const char* p = pe ? pe : ""; *p;) { peers.push_back(atoi(p)); while (*p && *p != ',') p++; if (*p == ',') p++; }
  return 1;
}
int LoRaClass::beginPacket(int) { txLen = 0; return 1; }
size_t LoRaClass::write(const uint8_t* b, size_t n) { if (txLen + n > sizeof txBuf) n = sizeof txBuf - txLen; memcpy(txBuf + txLen, b, n); txLen += n; return n; }
int LoRaClass::endPacket(bool) {
  usleep(60000);                                           // time on air
  for (int p : peers) {
    sockaddr_in a = {}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = htons(p);
    sendto(sock, txBuf, txLen, 0, (sockaddr*)&a, sizeof a);
  }
  return 1;
}
int LoRaClass::parsePacket(int) {
  if (rxPos < rxLen) return 0;
  int n = (int)recv(sock, rxBuf, sizeof rxBuf, 0);
  if (n <= 0) return 0;
  rxLen = n; rxPos = 0;
  return n;
}
int LoRaClass::available() { return rxLen - rxPos; }
int LoRaClass::read() { return rxPos < rxLen ? rxBuf[rxPos++] : -1; }
