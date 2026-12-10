/*
 * ZapLink — ESP32 Master (Final Merged)
 * PlatformIO (Arduino framework)
 *
 * MERGED FROM:
 *   - all_chips_together_latest.cpp   (OLED SH1106 display, displayAllChips,
 *                                      daisy-chain enumeration, I2C scanner
 *                                      with 0x3C exclusion)
 *   - webdashboard_master.cpp         (WiFi/Firebase, SocketState, pollSlaves,
 *                                      pushTelemetry, streamCallback,
 *                                      sendRelayCommand, energy accumulation,
 *                                      non-blocking buzzer, physical toggle
 *                                      echo to Firebase)
 *
 * FLOW:
 *   1. Enumeration phase (unchanged from both files — identical logic):
 *        - Drive START_PIN HIGH to wake the first chip in the chain.
 *        - Broadcast to 0x00 and assign sequential addresses 0x11, 0x12, ...
 *        - Run I2CScanner() (with 0x3C OLED exclusion) to build devices[].
 *        - Create Firebase socket defaults for each discovered chip.
 *   2. Polling phase:
 *        - Every POLL_INTERVAL_MS: poll all slaves (11-byte packet),
 *          update SocketState[], update lastReadings[], call displayAllChips().
 *          If physical relay toggle is detected, push new state to Firebase.
 *   3. Telemetry push:
 *        - Every TELEMETRY_PUSH_MS: push current/power/energy to Firebase.
 *   4. Dashboard stream:
 *        - Firebase stream on /devices/DEVICE_ID/sockets fires streamCallback()
 *          which schedules a pendingCmd on the matching socket.
 *          loop() executes it via sendRelayCommand() (I2C write to slave).
 *
 * Wiring (unchanged):
 *   ESP32 GPIO21 (SDA) ──── ATtiny814 PA1 (physical pin 11)
 *   ESP32 GPIO22 (SCL) ──── ATtiny814 PA2 (physical pin 12)
 *   Common GND          ──── GND
 *   Pull-ups: 4.7kΩ from SDA and SCL to 3.3V
 *
 * I2C packet format per chip (11 bytes, must match firmware/slave_module/slave_module.ino):
 *   [0]    : Status      (0xAA = valid, 0xEE = not ready)
 *   [1-4]  : Voltage     (float, IEEE 754, little-endian)
 *   [5-8]  : Current     (float, little-endian; 0.00 when relay OFF)
 *   [9]    : Relay state (0x01 = ON, 0x00 = OFF)
 *   [10]   : Checksum    (XOR of bytes 0-9)
 *
 * Socket <-> Firebase mapping:
 *   Address 0x11 -> "socket_11", 0x12 -> "socket_12", etc.
 *
 * OLED display (chip# | ON/OFF | current), one line per chip, redrawn
 * after every full poll pass. Chip numbering: address - 0x0F.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <FirebaseESP32.h>
#include <sys/time.h>

// ─────────────────────────────────────────────────────────────────────────────
//  OLED (from all_chips_together_latest.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
Adafruit_SH1106G display(128, 64, &Wire, -1);


const unsigned char zaplinkLogoBitmap[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x03, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x03, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x07, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x07, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3E, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3E, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x7C, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0xFC, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x1C, 0x00,
  0x00, 0xF8, 0xF8, 0x00, 0x3F, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x07, 0x80, 0x00, 0x3C, 0x00,
  0x01, 0xF0, 0xF0, 0x00, 0x3F, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x07, 0x80, 0x00, 0x3C, 0x00,
  0x03, 0xF0, 0xF0, 0x00, 0x3F, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x00, 0x00, 0x00, 0x3C, 0x00,
  0x03, 0xE0, 0xF0, 0x00, 0x1F, 0xFF, 0x03, 0x9C, 0x71, 0x80, 0xF0, 0x03, 0x8E, 0x30, 0x3C, 0x3E,
  0x07, 0xE1, 0xFF, 0xFE, 0x00, 0x3F, 0x0F, 0xFE, 0x7F, 0xE0, 0xF0, 0x07, 0x9F, 0xFC, 0x3C, 0x7E,
  0x07, 0xC1, 0xFF, 0xFF, 0x80, 0x7E, 0x1F, 0xFE, 0x7F, 0xF0, 0xF0, 0x07, 0x9F, 0xFE, 0x3C, 0xFC,
  0x0F, 0x81, 0xFF, 0xFF, 0x80, 0xFC, 0x3F, 0xFE, 0x7F, 0xF8, 0xF0, 0x07, 0x9F, 0xFF, 0x3D, 0xF8,
  0x1F, 0x80, 0xFF, 0xFF, 0x81, 0xF8, 0x3C, 0x7E, 0x7C, 0x7C, 0xF0, 0x07, 0x9F, 0x9F, 0x3F, 0xF0,
  0x1F, 0x00, 0x01, 0xFF, 0x03, 0xF0, 0x78, 0x3E, 0x78, 0x3C, 0xF0, 0x07, 0x9F, 0x0F, 0xBF, 0xC0,
  0x3E, 0x00, 0x00, 0x3E, 0x07, 0xE0, 0x78, 0x3E, 0x78, 0x3C, 0xF0, 0x07, 0x9E, 0x07, 0xBF, 0xC0,
  0x3E, 0x00, 0x00, 0x7E, 0x07, 0xC0, 0x78, 0x3E, 0x78, 0x3C, 0xF0, 0x07, 0x9E, 0x07, 0xBF, 0xE0,
  0x7C, 0x00, 0x00, 0x7C, 0x0F, 0x80, 0x78, 0x3E, 0x78, 0x3C, 0xF0, 0x07, 0x9E, 0x07, 0xBF, 0xF0,
  0xFF, 0xF8, 0x00, 0xF8, 0x1F, 0x40, 0x3E, 0x7E, 0x7C, 0x7C, 0xF0, 0x07, 0x9E, 0x07, 0xBE, 0xF8,
  0xFF, 0xFF, 0x81, 0xF8, 0x3F, 0xFF, 0x3F, 0xFE, 0x7F, 0xF8, 0xFF, 0xF7, 0x9E, 0x07, 0xBC, 0x7C,
  0xFF, 0xFF, 0x81, 0xF0, 0x3F, 0xFF, 0x1F, 0xFE, 0x7F, 0xF0, 0xFF, 0xF7, 0x9E, 0x07, 0xBC, 0x3E,
  0xFF, 0xFF, 0x83, 0xF0, 0x3F, 0xFF, 0x0F, 0xFE, 0x7F, 0xE0, 0xFF, 0xF7, 0x9E, 0x07, 0xBC, 0x3F,
  0x07, 0xFF, 0x83, 0xE0, 0x1F, 0xFF, 0x00, 0x1C, 0x78, 0x00, 0x7F, 0xE3, 0x8C, 0x03, 0x1C, 0x0B,
  0x00, 0x0F, 0x87, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0x8F, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0x8F, 0x80, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0x1F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x1F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3F, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3F, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3F, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3F, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x7F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};




// ─────────────────────────────────────────────────────────────────────────────
//  Configuration
// ─────────────────────────────────────────────────────────────────────────────
// Firebase credentials and device ID live in include/secrets.h (not committed).
// Copy include/secrets.example.h -> include/secrets.h and fill in your values.
#include "secrets.h"

#define START_PIN              5    // from all_chips_together_latest (startPin = 5)
#define BUZZER_PIN             19   // from all_chips_together_latest (#define Buzzer 19)
#define I2C_SDA_PIN            21
#define I2C_SCL_PIN            22
#define I2C_FREQ               100000UL

#define MAX_SOCKETS            10
#define PACKET_LEN             11
#define STATUS_VALID           0xAA
#define STATUS_NOT_READY       0xEE
#define RELAY_ON_BYTE          0x01
#define RELAY_OFF_BYTE         0x00

#define POLL_INTERVAL_MS       500UL
#define TELEMETRY_PUSH_MS      5000UL
#define CONFIG_PORTAL_TIMEOUT  180


#define NTP_SERVER1              "pool.ntp.org"
#define NTP_SERVER2              "time.google.com"
#define TIMER_CHECK_INTERVAL_MS  5000UL

// ─────────────────────────────────────────────────────────────────────────────
//  Globals — Firebase objects must be global (raw pointer lifetime requirement)
// ─────────────────────────────────────────────────────────────────────────────
WiFiManager    wm;
FirebaseData   fbdo;
FirebaseData   streamFbdo;
FirebaseAuth   fbAuth;
FirebaseConfig fbConfig;

const char* CUSTOM_PORTAL_CSS =
  "<style>button{background-color:#2ecc71 !important;}</style>";

byte totalChipsFound = 0;
byte devices[MAX_SOCKETS];

// ── SocketState (from webdashboard_master.cpp, unchanged) ────────────────────
struct SocketState {
  byte  address;
  bool  relayOn;
  float voltage;
  float current;
  float power;
  bool  valid;
  unsigned long lastEnergyMillis;
  float energyWh;
  bool  pendingCmd;
  bool  pendingState;

  // Hardware-enforced timer (absolute Unix ms, matches dashboard's Date.now())
  uint64_t timerEndsAt;
  bool     timerActive;
};
SocketState sockets[MAX_SOCKETS];

// ── Per-chip readings for OLED (from all_chips_together_latest.cpp, unchanged) ──
struct ChipReading {
  byte  address;
  bool  relayOn;
  float current;
  float power; // ADDED: to track power for OLED
  bool  valid;
};
ChipReading lastReadings[MAX_SOCKETS];

unsigned long lastPoll = 0;
unsigned long lastPush = 0;
unsigned long lastTimerCheck = 0;

// Non-blocking buzzer state (from webdashboard_master.cpp, unchanged)
unsigned long buzzerOffTime = 0;
bool offlineMode = false;   // true if WiFi couldn't connect after 5 attempts
bool buzzerActive           = false;

// ─────────────────────────────────────────────────────────────────────────────
//  Forward declarations
// ─────────────────────────────────────────────────────────────────────────────
bool connectWiFi();
void initFirebase();
void enumerateSlaves();
void I2CScanner();
String socketIdFor(byte addr);
void ensureSocketDefaults(byte addr);
void cleanupStaleSocketEntries();
int  indexForSocketId(const String& id);
void pollSlaves();
void pushTelemetry();
void sendRelayCommand(byte addr, bool on);
void setupStream();
void streamCallback(StreamData data);
void streamTimeoutCallback(bool timeout);
void displayAllChips();
void updateScreen(String message);
static float bytesToFloat(const uint8_t* b);
static bool  verifyChecksum(const uint8_t* pkt);
uint64_t nowEpochMs();
bool     extractJsonNumber(const String& json, const String& key, uint64_t& outValue);
void     checkTimers();



// ─────────────────────────────────────────────────────────────────────────────
//  OLED helpers (from all_chips_together_latest.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void updateScreen(String message) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(message);
  display.display();
}

void displayAllChips()
{
  display.clearDisplay();
  display.setCursor(0, 0);
  
  float totalCurrent = 0.0;
  float totalPower = 0.0;

  for (byte i = 0; i < totalChipsFound; i++) {
    byte chipNumber = lastReadings[i].address - 0x10; // Synchronized to match "Socket 1"

    if (!lastReadings[i].valid) {
      display.println(String(chipNumber) + " |-- |--A |--W");
      continue;
    }

    totalCurrent += lastReadings[i].current;
    totalPower += lastReadings[i].power;

    String stateStr = lastReadings[i].relayOn ? "ON " : "OFF";
    
    // Displays: "1 | ON | 1.23A | 280.5W"
    display.println(String(chipNumber+1) + " |" + stateStr + " |" +
                     String(lastReadings[i].current, 2) + "A |" + 
                     String(lastReadings[i].power, 1) + "W");
  }
  


  display.display();
}

// ─────────────────────────────────────────────────────────────────────────────
//  I2C helpers
// ─────────────────────────────────────────────────────────────────────────────
static float bytesToFloat(const uint8_t* b) {
  float f;
  memcpy(&f, b, 4);
  return f;
}

static bool verifyChecksum(const uint8_t* pkt) {
  uint8_t chk = 0;
  for (uint8_t i = 0; i < 10; i++) chk ^= pkt[i];
  return chk == pkt[10];
}

// Current time as absolute Unix milliseconds — comparable to the dashboard's
// JS Date.now() timestamps stored in timer_ends_at.
uint64_t nowEpochMs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return (uint64_t)tv.tv_sec * 1000ULL + (tv.tv_usec / 1000);
}

// Extracts a numeric field's value from a raw, un-parsed JSON object string,
// e.g. extractJsonNumber(payload, "timer_ends_at") on {"state":"ON","timer_ends_at":1735689600000}
bool extractJsonNumber(const String& json, const String& key, uint64_t& outValue) {
  String needle = "\"" + key + "\":";
  int idx = json.indexOf(needle);
  if (idx == -1) return false;

  int start = idx + needle.length();
  int end   = start;
  while (end < (int)json.length() && isDigit(json[end])) end++;
  if (end == start) return false;

  outValue = strtoull(json.substring(start, end).c_str(), nullptr, 10);
  return true;
}

// Checks every socket's stored timer against the current NTP-synced time
// and turns any expired socket OFF, mirroring the "timer only ever turns
// a socket OFF" rule from the original design notes.
void checkTimers() {
  uint64_t now = nowEpochMs();

  for (byte i = 0; i < totalChipsFound; i++) {
    if (!sockets[i].timerActive || sockets[i].timerEndsAt == 0) continue;
    if (now < sockets[i].timerEndsAt) continue;

    Serial.printf("[TIMER] 0x%02X timer expired -> OFF\n", sockets[i].address);

    sendRelayCommand(sockets[i].address, false);
    sockets[i].relayOn     = false;
    sockets[i].timerActive = false;
    sockets[i].timerEndsAt = 0;

    String path = "/devices/";
    path += DEVICE_ID;
    path += "/sockets/";
    path += socketIdFor(sockets[i].address);

    FirebaseJson j;
    j.set("state",         "OFF");
    j.set("timer_ends_at", 0);
    j.set("timer_minutes", 0);
    j.set("timer_request", false);
    Firebase.updateNode(fbdo, path, j);
  }
}


// ─────────────────────────────────────────────────────────────────────────────
//  I2C scanner (from all_chips_together_latest.cpp — keeps 0x3C exclusion
//  so the OLED address is never added to devices[])
// ─────────────────────────────────────────────────────────────────────────────
void I2CScanner() {
  totalChipsFound = 0;
  Serial.println(F("[I2C] Scanning bus..."));

  for (byte address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      if (address == 0x3C) { continue; } // skip OLED
      if (totalChipsFound < MAX_SOCKETS) {
        Serial.printf("[I2C] Device found at 0x%02X\n", address);
        devices[totalChipsFound] = address;
        totalChipsFound++;
      }
    } else if (error == 4) {
      Serial.printf("[I2C] Unknown error at 0x%02X\n", address);
    }
    delay(10);
  }

  if (totalChipsFound == 0)
    Serial.println(F("[I2C] No devices found."));
  else
    Serial.printf("[I2C] Scan complete. %d device(s).\n", totalChipsFound);
}

// ─────────────────────────────────────────────────────────────────────────────
//  WiFi (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
bool connectWiFi() {
  wm.setTitle("ZapLink Setup");
  wm.setCustomHeadElement(CUSTOM_PORTAL_CSS);
  wm.setConfigPortalTimeout(CONFIG_PORTAL_TIMEOUT);

  wm.setConnectTimeout(12);
  const uint8_t maxAttempts = 5;

  for (uint8_t attempt = 1; attempt <= maxAttempts; attempt++) {
    updateScreen("WiFi attempt " + String(attempt) + "/" + String(maxAttempts));
    Serial.printf("[WIFI] Attempt %d/%d...\n", attempt, maxAttempts);

    // Only the FINAL attempt is allowed to open the captive setup portal
    // (AP: "ZapLink-Setup"). Earlier attempts just retry saved credentials
    // quickly and silently, without blocking on the portal.
    wm.setEnableConfigPortal(attempt == maxAttempts);

    if (wm.autoConnect("ZapLink-Setup")) {
      Serial.print(F("[WIFI] Connected: "));
      Serial.println(WiFi.localIP());
      return true;
    }

    Serial.printf("[WIFI] Attempt %d failed\n", attempt);
    delay(1000);
  }

  Serial.println(F("[WIFI] All 5 attempts failed — continuing without WiFi"));
  return false;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Firebase init (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void initFirebase() {
  fbConfig.host = FIREBASE_HOST;
  fbConfig.signer.tokens.legacy_token = FIREBASE_AUTH;
  Firebase.begin(&fbConfig, &fbAuth);
  Firebase.reconnectWiFi(true);
  fbdo.setBSSLBufferSize(4096, 1024);
  streamFbdo.setBSSLBufferSize(4096, 1024);
  Serial.println(Firebase.ready() ? F("[FIREBASE] Ready") : F("[FIREBASE] NOT ready"));
}

// ─────────────────────────────────────────────────────────────────────────────
//  Daisy-chain enumeration (from webdashboard_master.cpp, unchanged logic;
//  calls I2CScanner() with 0x3C exclusion from all_chips_together_latest.cpp)
// ─────────────────────────────────────────────────────────────────────────────
void enumerateSlaves() {
  Serial.println(F("[ENUM] Starting daisy-chain address assignment..."));
  digitalWrite(START_PIN, HIGH);

  byte assigned = 0;
  for (byte i = 0; i < MAX_SOCKETS; i++) {
    byte newAddress = 0x11 + i;

    Wire.beginTransmission(0x00);
    delay(500);
    byte error = Wire.endTransmission();
    delay(500);

    if (error == 0) {
      Wire.beginTransmission(0x00);
      Wire.write(newAddress);
      Wire.endTransmission();

      assigned++;
      Serial.printf("[ENUM] Assigned chip #%d -> address 0x%02X\n", assigned, newAddress);
      delay(1500);
    } else {
      break;
    }
  }
  Serial.printf("[ENUM] Enumeration complete. %d chip(s) assigned.\n", assigned);

  I2CScanner(); // authoritative device list from live bus scan
}

// ─────────────────────────────────────────────────────────────────────────────
//  Firebase socket bootstrapping (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
String socketIdFor(byte addr) {
  char buf[16];
  snprintf(buf, sizeof(buf), "socket_%02X", addr);
  return String(buf);
}

void ensureSocketDefaults(byte addr) {
  String path = "/devices/";
  path += DEVICE_ID;
  path += "/sockets/";
  path += socketIdFor(addr);

  // ADDED: Force web dashboard to sync with physical boot state (OFF) and clear stale timers
  Firebase.setString(fbdo, path + "/state", "OFF");
  Firebase.setInt(fbdo, path + "/timer_ends_at", 0);

  // Force-correct the display name every boot (was writing hex address,
  // e.g. addr 0x11 -> "Socket 11"; now writes decimal chip number -> "Socket 1")
  String socketName = "Socket " + String(addr - 0x10 +1);
  Firebase.setString(fbdo, path + "/name", socketName);

  if (Firebase.getJSON(fbdo, path)) return;

  FirebaseJson defaults;
  defaults.set("name",           socketName);
  defaults.set("state",          "OFF");
  defaults.set("current",        0);
  defaults.set("power",          0);
  defaults.set("energy",         0);
  defaults.set("timer_request",  false);
  defaults.set("timer_minutes",  0);
  defaults.set("timer_ends_at",  0);

  if (Firebase.updateNode(fbdo, path, defaults))
    Serial.printf("[FIREBASE] Created %s\n", socketIdFor(addr).c_str());
  else
    Serial.printf("[FIREBASE] Failed to create %s: %s\n",
                  socketIdFor(addr).c_str(), fbdo.errorReason().c_str());
}

// Removes any /sockets/socket_XX entry from Firebase whose address is no
// longer present on the I2C bus — e.g. a modular unit was unplugged and
// the device rebooted. Runs once, at boot, after enumeration.
void cleanupStaleSocketEntries() {
  Serial.println(F("[CLEANUP] Checking for stale socket entries..."));

  String socketsPath = "/devices/";
  socketsPath += DEVICE_ID;
  socketsPath += "/sockets";

  if (!Firebase.getJSON(fbdo, socketsPath)) {
    Serial.println(F("[CLEANUP] No sockets node found — nothing to clean"));
    return;
  }

  FirebaseJson json;
  json.setJsonData(fbdo.jsonString());

  size_t count = json.iteratorBegin();
  int deleted = 0;

  for (size_t i = 0; i < count; i++) {
    String key, value;
    int type;
    json.iteratorGet(i, type, key, value);
    if (type != FirebaseJson::JSON_OBJECT) continue;

    bool stillPresent = false;
    for (byte j = 0; j < totalChipsFound; j++) {
      if (key == socketIdFor(devices[j])) { stillPresent = true; break; }
    }

    if (!stillPresent) {
      String deletePath = socketsPath;
      deletePath += "/";
      deletePath += key;
      if (Firebase.deleteNode(fbdo, deletePath)) {
        Serial.printf("[CLEANUP] Deleted stale entry: %s\n", key.c_str());
        deleted++;
      } else {
        Serial.printf("[CLEANUP] Failed to delete %s: %s\n", key.c_str(), fbdo.errorReason().c_str());
      }
    }
  }
  json.iteratorEnd();

  if (deleted == 0)
    Serial.println(F("[CLEANUP] No stale entries — database is clean"));
  else
    Serial.printf("[CLEANUP] Done. Removed %d stale entry/entries.\n", deleted);
}


int indexForSocketId(const String& id) {
  for (byte i = 0; i < totalChipsFound; i++) {
    if (socketIdFor(sockets[i].address) == id) return i;
  }
  return -1;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Slave polling — reads 11-byte packet from each chip.
//  Combines webdashboard_master.cpp's pollSlaves() (SocketState update,
//  energy accumulation, physical-toggle Firebase echo) with
//  all_chips_together_latest.cpp's lastReadings[] population so
//  displayAllChips() always has fresh data.
// ─────────────────────────────────────────────────────────────────────────────
void pollSlaves() {
  for (byte i = 0; i < totalChipsFound; i++) {
    byte addr = devices[i];
    uint8_t pkt[PACKET_LEN] = {0};
    uint8_t received = Wire.requestFrom((uint8_t)addr, (uint8_t)PACKET_LEN);

    // Always set the address so displayAllChips() can compute chip number
    lastReadings[i].address = addr;
    sockets[i].address      = addr;

    if (received != PACKET_LEN) {
      Serial.printf("[POLL] 0x%02X: expected %d bytes, got %d\n", addr, PACKET_LEN, received);
      sockets[i].valid    = false;
      lastReadings[i].valid = false;
      continue;
    }

    for (uint8_t j = 0; j < PACKET_LEN; j++) pkt[j] = Wire.read();

    if (!verifyChecksum(pkt)) {
      Serial.printf("[POLL] 0x%02X: checksum mismatch\n", addr);
      sockets[i].valid    = false;
      lastReadings[i].valid = false;
      continue;
    }

    if (pkt[0] == STATUS_NOT_READY || pkt[0] != STATUS_VALID) {
      sockets[i].valid    = false;
      lastReadings[i].valid = false;
      continue;
    }

    float voltage = bytesToFloat(&pkt[1]);
    float current = bytesToFloat(&pkt[5]);
    bool  relayOn = (pkt[9] == RELAY_ON_BYTE);

    // ── Update SocketState (from webdashboard_master.cpp) ────────────────
    sockets[i].voltage = voltage;
    sockets[i].current = current;
    sockets[i].power   = voltage * current;
    sockets[i].valid   = true;

    // Energy accumulation (Wh)
    unsigned long now = millis();
    if (sockets[i].lastEnergyMillis > 0) {
      float hours = (now - sockets[i].lastEnergyMillis) / 3600000.0f;
      sockets[i].energyWh += sockets[i].power * hours;
    }
    sockets[i].lastEnergyMillis = now;

    // Physical touch-sensor toggle detected — echo to Firebase immediately
    if (relayOn != sockets[i].relayOn) {
      Serial.printf("[POLL] 0x%02X physical toggle -> %s\n", addr, relayOn ? "ON" : "OFF");
      sockets[i].relayOn = relayOn;

      String path = "/devices/";
      path += DEVICE_ID;
      path += "/sockets/";
      path += socketIdFor(addr);
      path += "/state";
      Firebase.setString(fbdo, path, relayOn ? "ON" : "OFF");
    }

    // ── Update lastReadings for OLED (from all_chips_together_latest.cpp) ─
    lastReadings[i].relayOn = relayOn;
    lastReadings[i].current = relayOn ? current : 0.0f; 
    lastReadings[i].power   = relayOn ? sockets[i].power : 0.0f; // ADDED
    //lastReadings[i].current = current;
    lastReadings[i].valid   = true;

    Serial.println(F("──────────────────────────────"));
    Serial.printf("  Chip Addr: 0x%02X\n", addr);
    Serial.printf("  Relay   : %s\n",       relayOn ? "ON" : "OFF");
    Serial.printf("  Voltage : %.2f V\n",   voltage);
    Serial.printf("  Current : %.4f A\n",   current);
    Serial.printf("  Power   : %.2f W\n",   sockets[i].power);
    Serial.println(F("──────────────────────────────"));
  }

  // Redraw OLED with all chips at once after every full poll pass
  displayAllChips();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Telemetry push (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void pushTelemetry() {
  float totalCurrent = 0, totalPower = 0;

  for (byte i = 0; i < totalChipsFound; i++) {
    if (!sockets[i].valid) continue;

    String path = "/devices/";
    path += DEVICE_ID;
    path += "/sockets/";
    path += socketIdFor(sockets[i].address);

    // When relay is OFF, push 0 for current and power — mirrors the slave's
    // onRequest() behaviour (which also sends 0.0 in the packet when OFF)
    // and the OLED display (which shows 0.00A when OFF).
    float pushCurrent = sockets[i].relayOn ? sockets[i].current : 0.0f;
    float pushPower   = sockets[i].relayOn ? sockets[i].power   : 0.0f;

    FirebaseJson j;
    j.set("current", pushCurrent);
    j.set("power",   pushPower);
    j.set("energy",  sockets[i].energyWh / 1000.0f); // kWh

    Firebase.updateNode(fbdo, path, j);

    totalCurrent += pushCurrent;
    totalPower   += pushPower;
  }

  String envPath = "/devices/";
  envPath += DEVICE_ID;
  envPath += "/environment";

  FirebaseJson env;
  env.set("d_current",   totalCurrent);
  env.set("d_power",     totalPower / 1000.0f); // kW
  env.set("temperature", 28.5);                 // TEMP: replace with DS18B20 when wired

  Firebase.updateNode(fbdo, envPath, env);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Send relay command to a slave (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void sendRelayCommand(byte addr, bool on) {
  Wire.beginTransmission(addr);
  Wire.write(on ? RELAY_ON_BYTE : RELAY_OFF_BYTE);
  byte error = Wire.endTransmission();
  if (error != 0)
    Serial.printf("[CMD] Failed to write to 0x%02X (error %d)\n", addr, error);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Firebase stream setup (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void setupStream() {
  String path = "/devices/";
  path += DEVICE_ID;
  path += "/sockets";

  if (!Firebase.beginStream(streamFbdo, path.c_str())) {
    Serial.printf("[STREAM] Begin error: %s\n", streamFbdo.errorReason().c_str());
    return;
  }
  Firebase.setStreamCallback(streamFbdo, streamCallback, streamTimeoutCallback);
  Serial.printf("[STREAM] Listening on %s\n", path.c_str());
}

// ─────────────────────────────────────────────────────────────────────────────
//  Stream callback (from webdashboard_master.cpp, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void streamCallback(StreamData data) {
  String path      = data.dataPath();
  String valueStr  = data.stringData();
  String eventType = data.eventType();

  Serial.println(F("\n====== [FIREBASE TOGGLE DIAGNOSTIC] ======"));
  Serial.printf("Raw Data Path : %s\n", path.c_str());
  Serial.printf("Raw Value     : %s\n", valueStr.c_str());
  Serial.printf("Event Type    : %s\n", eventType.c_str());
  Serial.println(F("=========================================="));

  if (path.length() == 0 || path == "/") return;

  String   addrStr        = "";
  bool     hasTargetState = false;
  bool     targetState    = false;
  bool     hasTimerUpdate = false;
  uint64_t timerEndsAtVal = 0;

  int secondSlash = path.indexOf('/', 1);

  if (secondSlash == -1) {
    // CASE 1: Full socket node update e.g. path = "/socket_11"
    addrStr = path.substring(1);

    if (valueStr.indexOf("\"state\":\"ON\"") != -1) {
      targetState = true;  hasTargetState = true;
    } else if (valueStr.indexOf("\"state\":\"OFF\"") != -1) {
      targetState = false; hasTargetState = true;
    }

    if (extractJsonNumber(valueStr, "timer_ends_at", timerEndsAtVal)) {
      hasTimerUpdate = true;
    }
  } else {
    // CASE 2: Leaf node update e.g. path = "/socket_11/state" or "/socket_11/timer_ends_at"
    addrStr    = path.substring(1, secondSlash);
    String key = path.substring(secondSlash + 1);

    if (key == "state") {
      targetState    = (valueStr == "ON");
      hasTargetState = true;
    } else if (key == "timer_ends_at") {
      timerEndsAtVal = strtoull(valueStr.c_str(), nullptr, 10);
      hasTimerUpdate = true;
    }
  }

  // A timer-only update (socket already ON, just setting a cutoff) carries
  // no state change — don't bail out before handling it.
  if (!hasTargetState && !hasTimerUpdate) return;

  int idx = indexForSocketId(addrStr);
  if (idx == -1) {
    Serial.printf("[STREAM] Unknown socket ID: %s\n", addrStr.c_str());
    return;
  }

  if (hasTimerUpdate) {
    sockets[idx].timerEndsAt = timerEndsAtVal;
    sockets[idx].timerActive = (timerEndsAtVal > 0);
    Serial.printf("[TIMER] %s timer set, ends at epoch-ms %llu\n",
                  addrStr.c_str(), (unsigned long long)timerEndsAtVal);
  }

  if (!hasTargetState) return;

  // Echo protection — drop if hardware already matches the requested state
  if (sockets[idx].relayOn == targetState) {
    Serial.printf("[STREAM] Echo ignored for %s (already %s)\n",
                  addrStr.c_str(), targetState ? "ON" : "OFF");
    return;
  }

  // Set relayOn HERE, at queue time — not later in loop(). loop() can stall
  // inside pushTelemetry()'s blocking Firebase.updateNode() calls; if relayOn
  // only updates once the command is dequeued, a toggle arriving during that
  // stall gets compared against the STALE value and wrongly dropped as an echo.
  sockets[idx].relayOn = targetState;

  // Manual OFF from the dashboard cancels any running/pending timer.
  if (!targetState) {
    sockets[idx].timerActive = false;
    sockets[idx].timerEndsAt = 0;
  }

  sockets[idx].pendingState = targetState;
  sockets[idx].pendingCmd   = true;

  Serial.printf("[STREAM] Command scheduled -> %s turning %s\n",
                addrStr.c_str(), targetState ? "ON" : "OFF");
}

void streamTimeoutCallback(bool timeout) {
  if (timeout) Serial.println(F("[STREAM] Timeout — reconnecting..."));
}

// ─────────────────────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== ZapLink Master — Starting ===\n"));

  pinMode(START_PIN,  OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(START_PIN,  LOW);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQ);

  // ── OLED init (from all_chips_together_latest.cpp, unchanged) ────────────
  if (!display.begin(0x3C, true)) {
    Serial.println(F("SH1106 allocation failed"));
    for (;;);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  // Draw the logo at X=0, Y=10
  display.drawBitmap(0, 0, zaplinkLogoBitmap, 128, 64, SH110X_WHITE);
  display.display();
  delay(1500);
  display.setCursor(35, 40);
  display.println("ZAPLINK ON");
  display.display();


  

  updateScreen("Connecting to WiFi...");
  offlineMode = !connectWiFi();

  if (!offlineMode) {
    updateScreen("Syncing time...");
    configTime(0, 0, NTP_SERVER1, NTP_SERVER2); // UTC — matches JS Date.now()
    Serial.print(F("[NTP] Waiting for sync"));
    while (time(nullptr) < 100000) { // still near epoch 0 = not synced yet
      delay(250);
      Serial.print(".");
    }
    Serial.println();
    Serial.printf("[NTP] Synced. Epoch: %ld\n", (long)time(nullptr));

    initFirebase();
  } else {
    updateScreen("Offline mode\n(no WiFi/cloud)");
    delay(1500);
  }

  updateScreen("Starting Address Assignment...");
  enumerateSlaves();

  // Initialise SocketState and lastReadings for each discovered chip
  for (byte i = 0; i < totalChipsFound; i++) {
    sockets[i].address          = devices[i];
    sockets[i].relayOn          = false;
    sockets[i].valid            = false;
    sockets[i].lastEnergyMillis = 0;
    sockets[i].energyWh         = 0;
    sockets[i].pendingCmd       = false;
    sockets[i].pendingState     = false;

    sockets[i].timerEndsAt      = 0;
    sockets[i].timerActive      = false;

    lastReadings[i].address = devices[i];
    lastReadings[i].valid   = false;

    ensureSocketDefaults(devices[i]);
  }

  cleanupStaleSocketEntries();

  setupStream();

  updateScreen("Total chips: " + String(totalChipsFound));
  delay(1000);

  Serial.printf("\n[READY] %d socket(s) online.\n\n", totalChipsFound);
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // 1. Execute any pending dashboard relay commands (from webdashboard_master.cpp)
  for (byte i = 0; i < totalChipsFound; i++) {
    if (sockets[i].pendingCmd) {
      Serial.println(F("WEB IS CONNECTED"));

      // Non-blocking buzzer confirmation (from webdashboard_master.cpp, unchanged)
      digitalWrite(BUZZER_PIN, HIGH);
      buzzerOffTime = millis() + 200;
      buzzerActive  = true;

      sendRelayCommand(sockets[i].address, sockets[i].pendingState);
      // relayOn already applied in streamCallback() at queue time — see note there.
      sockets[i].pendingCmd = false;
    }
  }

  // Turn off buzzer asynchronously when timer expires
  if (buzzerActive && millis() >= buzzerOffTime) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerActive = false;
  }

  // 2. Poll all slaves, update OLED
  if (now - lastPoll >= POLL_INTERVAL_MS) {
    lastPoll = now;
    pollSlaves();   // populates both sockets[] and lastReadings[], calls displayAllChips()
  }

  // 3. Push telemetry to Firebase
  if (now - lastPush >= TELEMETRY_PUSH_MS) {
    lastPush = now;
    pushTelemetry();
  }

  // 4. Timer enforcement
  if (now - lastTimerCheck >= TIMER_CHECK_INTERVAL_MS) {
    lastTimerCheck = now;
    checkTimers();
  }
}
