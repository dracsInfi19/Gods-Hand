#pragma once
#include <stdint.h>
struct TinyGPSLoc { bool isValid() { return true; } uint32_t age() { return 0; } double lat() { return 10.0; } double lng() { return 76.0; } };
struct TinyGPSHdop { bool isValid() { return true; } double hdop() { return 1.0; } };
struct TinyGPSSats { uint32_t value() { return 8; } };
class TinyGPSPlus { public: TinyGPSLoc location; TinyGPSHdop hdop; TinyGPSSats satellites; bool encode(char) { return true; } };
