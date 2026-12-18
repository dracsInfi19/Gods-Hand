// Mock of the Sandeep Mistry "LoRa" library: packets travel over UDP on localhost.
#pragma once
#include "Arduino.h"
#include <stddef.h>
#include <stdint.h>

class LoRaClass {
 public:
  void setPins(int, int, int) {}
  int begin(long freq);
  void setSpreadingFactor(int) {}
  void setSignalBandwidth(long) {}
  void setCodingRate4(int) {}
  void setPreambleLength(long) {}
  void setSyncWord(int) {}
  void enableCrc() {}
  void setTxPower(int) {}
  int beginPacket(int = 0);
  size_t write(const uint8_t* buf, size_t size);
  int endPacket(bool = false);
  int parsePacket(int = 0);
  int available();
  int read();
  int packetRssi() { return -90; }
  float packetSnr() { return 7.0f; }
};
extern LoRaClass LoRa;
