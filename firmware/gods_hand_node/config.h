// Gods Hand node firmware configuration.
// For each board edit SECTION 1 (role and ID) and, if needed, SECTION 2 (board type), then upload.
// Most values can also be overridden with a compiler flag, e.g. -DNODE_ROLE=ROLE_RELAY -DNODE_ID=3.
#pragma once

#define ROLE_SOS 1
#define ROLE_RELAY 2
#define ROLE_GATEWAY 3

#define BOARD_GENERIC_DEVKIT 1   // ESP32 DevKit + SX1278/SX1276 module (RA-02, etc.) wired as in firmware/README.md
#define BOARD_TTGO_LORA32 2      // LilyGO TTGO LoRa32 V2.1 / T3 V1.6.1 (SX1276, SX1278 variants)
#define BOARD_HELTEC_V2 3        // Heltec WiFi LoRa 32 V2 (SX1276)

// ===================== SECTION 1: ROLE AND ID (change per board) =====================
//   board A: ROLE_SOS     NODE_ID 1
//   board B: ROLE_SOS     NODE_ID 2
//   board C: ROLE_RELAY   NODE_ID 3
//   board D: ROLE_GATEWAY NODE_ID 0   (the board connected to the laptop)
#ifndef NODE_ROLE
#define NODE_ROLE ROLE_SOS
#endif
#ifndef NODE_ID
#define NODE_ID 1
#endif

// ===================== SECTION 2: BOARD AND PINS =====================
#ifndef BOARD
#define BOARD BOARD_GENERIC_DEVKIT
#endif

#if BOARD == BOARD_GENERIC_DEVKIT
  #define LORA_SCK 18
  #define LORA_MISO 19
  #define LORA_MOSI 23
  #define LORA_SS 5
  #define LORA_RST 14
  #define LORA_DIO0 26
  #define LED_PIN 2
#elif BOARD == BOARD_TTGO_LORA32
  #define LORA_SCK 5
  #define LORA_MISO 19
  #define LORA_MOSI 27
  #define LORA_SS 18
  #define LORA_RST 23          // LoRa32 V1.0 uses 14 here
  #define LORA_DIO0 26
  #define LED_PIN 25
#elif BOARD == BOARD_HELTEC_V2
  #define LORA_SCK 5
  #define LORA_MISO 19
  #define LORA_MOSI 27
  #define LORA_SS 18
  #define LORA_RST 14
  #define LORA_DIO0 26
  #define LED_PIN 25
#else
  #error "Unknown BOARD"
#endif

// Inputs for ROLE_SOS boards (button between pin and GND; internal pull-up is used).
#define BTN_SOS_PIN 32           // short press = send SOS, hold LONG_PRESS_MS = cancel SOS
#define BTN_KIND_PIN 33          // cycles the emergency kind: medical -> trapped -> supplies
#define LONG_PRESS_MS 2000

// Optional battery sensing: LiPo through a 2 x 100 kOhm divider to an ADC1 pin (32-39).
// -1 = no sensing, the fixed value below is reported.
#ifndef BATT_ADC_PIN
#define BATT_ADC_PIN -1          // e.g. 34
#endif
#define BATT_DIVIDER 2.0f
#define BATT_FIXED_PCT 100

// Optional GPS module (NEO-6M etc.) on UART2. 0 = use the fixed coordinates in SECTION 5.
#ifndef USE_GPS
#define USE_GPS 0
#endif
#define GPS_RX_PIN 16            // ESP32 RX2  <- GPS TX
#define GPS_TX_PIN 17            // ESP32 TX2  -> GPS RX
#define GPS_BAUD 9600

// ===================== SECTION 3: RADIO =====================
// Use the frequency your module is built for and that is legal in your region.
//   868 MHz / 915 MHz modules (SX1276): 866E6 is inside India's 865-867 MHz licence-free band.
//   433 MHz modules (SX1278, e.g. RA-02): 433E6.
// ALL FOUR BOARDS MUST USE IDENTICAL RADIO SETTINGS. NEVER transmit without an antenna attached.
#ifndef LORA_FREQ_HZ
#define LORA_FREQ_HZ 866E6
#endif
#define LORA_SF 7
#define LORA_BW 125E3
#define LORA_CR_DENOM 5          // coding rate 4/5
#define LORA_SYNC 0x12
#ifndef LORA_TX_DBM
#define LORA_TX_DBM 14
#endif

// ===================== SECTION 4: TIMING =====================
// HB_PERIOD_MS must equal the server's --hb-period (seconds) x 1000.
#ifndef HB_PERIOD_MS
#define HB_PERIOD_MS 5000UL
#endif
#ifndef SOS_RETRY_MS
#define SOS_RETRY_MS 8000UL      // an SOS is re-sent until the gateway ACK arrives (store-and-forward)
#endif
#ifndef DEDUP_WINDOW_MS
#define DEDUP_WINDOW_MS 4000UL   // relay drops (src, seq) copies seen within this window; must be < SOS_RETRY_MS
#endif
#define NEIGHBOR_TIMEOUT_MS (3 * HB_PERIOD_MS)
#define FWD_DELAY_MIN_MS 60      // random delay before a relay forwards (avoids collisions)
#define FWD_DELAY_MAX_MS 250
#define DEFAULT_TTL 8

// ===================== SECTION 5: POSITION (used when USE_GPS = 0) =====================
// Virtual positions in a 600 m deployment around the map origin of sosmesh/gps.py (10.0, 76.3).
// Degrees x 1,000,000.
#if NODE_ID == 0
  #define NODE_LAT_E6 10000000L
  #define NODE_LON_E6 76300000L
#elif NODE_ID == 1
  #define NODE_LAT_E6 10000989L
  #define NODE_LON_E6 76305114L
#elif NODE_ID == 2
  #define NODE_LAT_E6 9998741L
  #define NODE_LON_E6 76305205L
#elif NODE_ID == 3
  #define NODE_LAT_E6 10000000L
  #define NODE_LON_E6 76302740L
#else
  #define NODE_LAT_E6 10000000L
  #define NODE_LON_E6 76300000L
#endif
#define FIX_HDOP10 12            // reported HDOP x 10 for the fixed position
#define FIX_SATS 9

// ===================== SECTION 6: SOS CONTENT (ROLE_SOS) =====================
// Defaults for a node; the KIND button changes the kind at run time.
#if NODE_ID == 1
  #define SOS_KIND 0             // 0 medical, 1 trapped, 2 supplies
  #define SOS_FLAGS (1 << 2)     // child (1<<2), elderly (1<<3), injured (1<<4)
  #define SOS_MOTION 1           // 0 moving, 1 still, 2 dropped
#elif NODE_ID == 2
  #define SOS_KIND 1
  #define SOS_FLAGS 0
  #define SOS_MOTION 0
#else
  #define SOS_KIND 0
  #define SOS_FLAGS 0
  #define SOS_MOTION 0
#endif

// ===================== SECTION 7: RANGE SIMULATION =====================
// All four boards sit on one desk, so every radio hears every other one. With SIMULATE_RANGE = 1 a
// board ignores packets sent DIRECTLY (hop 0) by nodes outside ALLOWED_DIRECT, which reproduces
// the demo topology  SOS 1, SOS 2 -- relay 3 -- gateway 0  and makes the partition real when the
// relay is switched off. Set to 0 for a real deployment where distance decides who hears whom.
#ifndef SIMULATE_RANGE
#define SIMULATE_RANGE 1
#endif
#if NODE_ROLE == ROLE_GATEWAY
  #define ALLOWED_DIRECT_LIST 3
#elif NODE_ROLE == ROLE_RELAY
  #define ALLOWED_DIRECT_LIST 0, 1, 2
#else
  #define ALLOWED_DIRECT_LIST 3
#endif

#if NODE_ROLE == ROLE_GATEWAY && NODE_ID != 0
  #error "The gateway must have NODE_ID 0"
#endif
#if NODE_ROLE != ROLE_GATEWAY && NODE_ID == 0
  #error "NODE_ID 0 is reserved for the gateway"
#endif
