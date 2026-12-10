/*
 * ATtiny814 SSNR - I2C Slave (Daisy-Chain Address Assignment + Power Readings + Web Dashboard Control)
 *
 * MERGED FROM:
 *   - daisy_powerIC_slave_latest.ino  (daisy-chain enumeration + HLW8032 + relay/touch)
 *   - webdashboard_slave.ino          (operationalCommand handler with state-guard)
 *
 * PHASE 1 - ENUMERATION:
 *   inputPin  (PIN_PA6) : Receives HIGH signal from previous chip (or ESP32 startPin)
 *   outputPin (PIN_PB1) : Sends HIGH signal to next chip in the chain
 *   ledPin    (PIN_PB0) : Indicator LED
 *   Joins bus as 0x00, waits for Master to broadcast a new unique address,
 *   re-joins the bus under that new address, then passes the torch to the
 *   next chip by driving outputPin HIGH.
 *
 * PHASE 2 - OPERATIONAL (from daisy_powerIC_slave_latest.ino, unchanged):
 *   HLW8032 UART RX  : PB3 (physical pin 6)  -- USART0 default RX, no PORTMUX needed
 *   I2C SDA          : PA1 (physical pin 11) -- Wire.swap(1)
 *   I2C SCL          : PA2 (physical pin 12) -- Wire.swap(1)
 *   relay            : PIN_PA4
 *   touch_sensor     : PIN_PA5
 *
 *   Once myAddress is assigned, the chip re-attaches Wire.onRequest(onRequest)
 *   under its NEW unique address so the ESP32 master can poll this specific
 *   chip's voltage/current data.
 *
 * I2C packet sent to master on request (11 bytes, unchanged):
 *   [0]    : Status      (0xAA = valid, 0xEE = no data yet)
 *   [1-4]  : Voltage     (float, IEEE 754, little-endian)
 *   [5-8]  : Current     (float, IEEE 754, little-endian) — 0.00 when relay OFF
 *   [9]    : Relay state (0x01 = ON, 0x00 = OFF)
 *   [10]   : Checksum    (XOR of bytes 0-9)
 *
 * REMOTE RELAY CONTROL (web dashboard → master → slave, from webdashboard_slave.ino):
 *   Master writes a single command byte to this chip's I2C address:
 *     0x01 → force relay ON  (only acts if relay is currently OFF)
 *     0x00 → force relay OFF (only acts if relay is currently ON)
 *   Captured by receiveEvent() as operationalCommand.
 *   Applied in loop() with state-guard, then cleared to 0xFF (no-op sentinel).
 *   Touch-sensor toggle works independently — both paths write to state.
 *
 * Toolchain        : megaTinyCore in Arduino IDE
 * Install library  : Sketch -> Include Library -> Add .ZIP Library
 *                    https://github.com/ahmedarif193/Hlw8032
 */

#include <Wire.h>
#include <Hlw8032.h>
#include <FastLED.h>

// ── Daisy-chain enumeration pins (from daisy_powerIC_slave_latest.ino, unchanged) ──
const int inputPin  = PIN_PA6;  // Receives HIGH signal from previous chip (or ESP32)
const int outputPin = PIN_PB1;  // Sends HIGH signal to next chip
const int ledPin    = PIN_PB0;  // Indicator LED

// 'volatile' required — modified inside an interrupt
volatile byte receivedAddress    = 0;
volatile byte operationalCommand = 0xFF; // 0xFF = no command pending; 0x01 = ON, 0x00 = OFF

byte myAddress      = 0;
bool adress_assigned = false;
bool i2cStarted     = false;

// ── Relay / touch sensor pins (from daisy_powerIC_slave_latest.ino, unchanged) ──
#define relay        PIN_PA4
#define touch_sensor PIN_PA5
#define led   PIN_PA7
int state = LOW;
int last_state = LOW;
float threshold = 0.6;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 300; // from webdashboard_slave.ino (was 1000)

// ── HLW8032 configuration (from daisy_powerIC_slave_latest.ino, unchanged) ──
#define HLW_BAUD          4800
#define CURRENT_SHUNT_OHM 0.001f

static Hlw8032 hlw;

// ── Shared power data (written by callback, read by I2C ISR) ─────────────────
volatile float g_voltage   = 0.0f;
volatile float g_current   = 0.0f;
volatile bool  g_dataValid = false;
float k_v = 230 / 10634601.00;

// ── I2C transmit buffer ───────────────────────────────────────────────────────
static uint8_t txBuf[11];

#define V_SCALE  (230.0f / 10586009.0f)
#define I_SCALE  (0.3261f/0.03f)

// ─────────────────────────────────────────────────────────────────────────────
// I2C receive handler
// Enumeration phase : reads the new address broadcast from master (0x00)
// Operational phase : reads remote relay commands (0x01 ON / 0x00 OFF)
// ─────────────────────────────────────────────────────────────────────────────
void receiveEvent(int bytes) {
    if (!adress_assigned) {
        // Enumeration phase: read new address assigned by master
        if (Wire.available()) receivedAddress = Wire.read();
    } else {
        // Operational phase: capture remote relay command
        if (Wire.available()) operationalCommand = Wire.read();
    }
    while (Wire.available()) Wire.read();
}

// ─────────────────────────────────────────────────────────────────────────────
// HLW8032 power data callback (from daisy_powerIC_slave_latest.ino, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void onPowerData(int magic, float Vrms, float Irms, float P, float CF)
{
  uint8_t savedSREG = SREG;
  cli();
  g_voltage   = Vrms * V_SCALE;
  g_current   = Irms * I_SCALE;
  g_dataValid = true;
  SREG = savedSREG;
}

// ─────────────────────────────────────────────────────────────────────────────
// I2C requestEvent — fired by Wire ISR when master does a read
// (from daisy_powerIC_slave_latest.ino, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void onRequest()
{
  if (g_dataValid)
  {
    float v = g_voltage;
    float i = (state == HIGH) ? g_current : 0.0f;

    txBuf[0] = 0xAA;
    memcpy(&txBuf[1], &v, 4);
    memcpy(&txBuf[5], &i, 4);
  }
  else
  {
    txBuf[0] = 0xEE;
    memset(&txBuf[1], 0, 8);
  }

  txBuf[9] = (state == HIGH) ? 0x01 : 0x00;

  uint8_t chk = 0;
  for (uint8_t k = 0; k < 10; k++) chk ^= txBuf[k];
  txBuf[10] = chk;

  Wire.write(txBuf, 11);
}

// ─────────────────────────────────────────────────────────────────────────────
// Bring up HLW8032 USART + relay/touch pins.
// (from daisy_powerIC_slave_latest.ino, unchanged)
// ─────────────────────────────────────────────────────────────────────────────
void startPowerMonitoring()
{
  hlw.setCF(CURRENT_SHUNT_OHM);
  hlw.setVF(k_v);
  hlw.onReceiveCallBack(onPowerData);

  uint32_t baud_reg = (uint32_t)64 * F_CPU / (16UL * HLW_BAUD);
  USART0.BAUD  = (uint16_t)baud_reg;
  USART0.CTRLC = USART_CMODE_ASYNCHRONOUS_gc
               | USART_PMODE_EVEN_gc
               | USART_SBMODE_1BIT_gc
               | USART_CHSIZE_8BIT_gc;
  USART0.CTRLB = USART_RXEN_bm;

  pinMode(touch_sensor, INPUT_PULLUP);
  pinMode(relay, OUTPUT);
  digitalWrite(relay, state);
}
CRGB pixel[1];
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  pinMode(inputPin, INPUT);   // megaTinyCore supports this on the ATtiny814
  pinMode(outputPin, OUTPUT);
  
  Wire.swap(1);
  digitalWrite(outputPin, LOW);
  Wire.onRequest(onRequest);
  startPowerMonitoring();
  FastLED.addLeds<WS2812B, led, GRB>(pixel, 1);
  FastLED.setBrightness(50);
  FastLED.clear();
  FastLED.show();

  // ── PHASE 1: Daisy-chain address enumeration ─────────────────────────────
  // Waits for inputPin HIGH from previous chip (or ESP32 startPin),
  // joins bus as 0x00, receives new address from master, re-joins under
  // that address, then pulses outputPin HIGH to wake the next chip.
  while (!adress_assigned) {

    if (digitalRead(inputPin) == HIGH && !i2cStarted) {
      Wire.begin(0x00);
      Wire.onReceive(receiveEvent);
      i2cStarted = true;
    }

    if (i2cStarted && receivedAddress != 0 && myAddress == 0) {
      myAddress = receivedAddress;

      Wire.end();
      Wire.swap(1);
      Wire.begin(myAddress);
      Wire.onReceive(receiveEvent);

      digitalWrite(outputPin, HIGH); // pass the torch to the next chip
      adress_assigned = true;
    }
  }

  delay(1000);

  // ── PHASE 2: Start power monitoring under the newly assigned address ──────

 
}

// ─────────────────────────────────────────────────────────────────────────────
void loop() {

  // ── Remote relay command handler (from webdashboard_slave.ino) ───────────
  // receiveEvent() stores the command in operationalCommand.
  // Read and clear it atomically, then apply only if it changes current state.
  // State-guard prevents redundant relay switching (matches webdashboard_slave.ino).
  byte cmd = operationalCommand;
  operationalCommand = 0xFF;

  if (cmd == 0x01 && state != HIGH) {
    state = HIGH;
    digitalWrite(relay, state);
  } else if (cmd == 0x00 && state != LOW) {
    state = LOW;
    digitalWrite(relay, state);
  }

  // ── Physical touch-sensor toggle (from daisy_powerIC_slave_latest.ino, unchanged) ──
  if (digitalRead(touch_sensor) == HIGH && (millis() - lastDebounceTime) > debounceDelay) {
    state = !state;
    digitalWrite(relay, state ? HIGH : LOW);
    lastDebounceTime = millis();
  }

  // ── HLW8032 UART polling (from daisy_powerIC_slave_latest.ino, unchanged) ──
  if (USART0.STATUS & USART_RXCIF_bm)
  {
    uint8_t errFlags = USART0.RXDATAH;
    uint8_t data     = USART0.RXDATAL;

    if (!(errFlags & (USART_FERR_bm | USART_PERR_bm)))
    {
      hlw.rxProcess(data);
    }
  }
CRGB desiredColor;
if (state == HIGH) {
  desiredColor = (g_current > threshold) ? CRGB(255, 0, 0) : CRGB(0, 255, 0);
} else {
  desiredColor = CRGB(0, 0, 0);
}

static CRGB lastColor = CRGB(0, 0, 0);
if (desiredColor != lastColor) {
  pixel[0] = desiredColor;
  FastLED.show();
  lastColor = desiredColor;
}
last_state = state;

}
