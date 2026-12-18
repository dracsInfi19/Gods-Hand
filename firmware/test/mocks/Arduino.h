// Minimal Arduino/ESP32 runtime for compiling and running the sketch on a PC (tests only).
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
#define SERIAL_8N1 0

uint32_t millis();
void delay(uint32_t ms);
long random(long max);
long random(long min, long max);
void randomSeed(unsigned long seed);
void pinMode(uint8_t pin, uint8_t mode);
int digitalRead(uint8_t pin);
void digitalWrite(uint8_t pin, uint8_t v);
uint32_t analogReadMilliVolts(uint8_t pin);

class SerialMock {
 public:
  void begin(unsigned long) {}
  int available();
  int read();
  void print(const char* s);
  void println(const char* s = "");
  int printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
};
extern SerialMock Serial;

class HardwareSerial {
 public:
  explicit HardwareSerial(int) {}
  void begin(unsigned long, uint32_t = 0, int = -1, int = -1) {}
  int available() { return 0; }
  int read() { return -1; }
};
