/*
 * iRacing USB HID Button Box — Rev 2 Firmware
 * Board:   Siyeenove Leonardo R3 (ATmega32U4, arduino:avr:leonardo)
 * Carrier: ElectroCookie Solderable Breadboard
 *
 * Pin Map:
 *   D2  -> OLED SDA (0.96" SSD1306, 128x64, I2C 0x3C, 200 kHz)
 *   D3  -> OLED SCL (module has onboard 662K 3.3V regulator, powered from 5V rail)
 *   D4  -> 7mm Momentary Button #1 (INPUT_PULLUP; HID #1)
 *   D5  -> 7mm Momentary Button #2 (INPUT_PULLUP; HID #2)
 *   D6  -> 12mm Momentary Button   (INPUT_PULLUP; HID #3, deferred on Rev 2 build)
 *   D7  -> KY-040 Encoder #1 CLK   (INPUT_PULLUP)
 *   D8  -> KY-040 Encoder #1 DT    (INPUT_PULLUP)
 *   D9  -> KY-040 Encoder #1 SW    (INPUT_PULLUP; HID #4 + toggles Red LED A0)
 *   D10 -> KY-040 Encoder #2 CLK   (INPUT_PULLUP; Fan Speed +/-5% + HID #8/#9)
 *   D11 -> KY-040 Encoder #2 DT    (INPUT_PULLUP; Fan Speed +/-5% + HID #8/#9)
 *   D12 -> KY-040 Encoder #2 SW    (INPUT_PULLUP; Fan mute/unmute toggle + HID #5)
 *   D13 -> RESERVED (PIN_FAN_PWM_RESERVED) for future fan driver PWM output
 *   A0  -> 5mm Red LED Anode       (Cathode -> 220/330 ohm resistor -> GND; ENC1_SW latch)
 *   A1  -> 5mm Blue LED Anode      (Cathode -> 220/330 ohm resistor -> GND; ON when fan > 0%)
 *
 * Wiring Notes:
 *   - Internal INPUT_PULLUP is enabled on all push buttons and encoder SW pins,
 *     so NO external 10k ohm pull-up resistors are needed.
 *   - OLED VCC connects to the shared 5V rail (onboard 662K 3.3V LDO).
 *   - Use 220 ohm series resistors on LEDs (or 330 ohm for extra-bright
 *     red/yellow/orange LEDs).
 *
 * USB HID Virtual Button Map (9 buttons, 0 axes, 0 hats):
 *   0 (Win #1): 7mm Push Button #1 (D4)    - Momentary
 *   1 (Win #2): 7mm Push Button #2 (D5)    - Momentary
 *   2 (Win #3): 12mm Push Button   (D6)    - Momentary (deferred hardware)
 *   3 (Win #4): Encoder #1 SW      (D9)    - Momentary (+ latches Red LED A0)
 *   4 (Win #5): Encoder #2 SW      (D12)   - Momentary (+ fan mute/unmute; Blue LED A1 tracks fan > 0%)*
 *   5 (Win #6): Encoder #1 CW      (D7/8)  - 50 ms pulse per detent
 *   6 (Win #7): Encoder #1 CCW     (D7/8)  - 50 ms pulse per detent
 *   7 (Win #8): Encoder #2 CW      (D10/11)- 50 ms pulse per detent (+ fan +5%)*
 *   8 (Win #9): Encoder #2 CCW     (D10/11)- 50 ms pulse per detent (+ fan -5%)*
 *   * Set FAN_ENC_SUPPRESS_HID to 1 to suppress HID output for Encoder #2.
 *
 * Serial Command Protocol (115200 baud, newline/CR terminated, non-blocking):
 *   FAN:OFF       -> Set fan speed to 0% (OFF)
 *   FAN:0..100    -> Set fan speed to 0..100%
 *   FAN:?         -> Query current fan state (replies FAN:OFF or FAN:<N>)
 */

#include <Wire.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>
#include <Joystick.h>
#include <avr/pgmspace.h>
#include <string.h>

// -----------------------------------------------------------------------------
// Compile-Time Feature Flags
// -----------------------------------------------------------------------------
// Default 0 keeps Encoder #2 USB HID buttons active (SW=5, CW=8, CCW=9).
// Set to 1 to use Encoder #2 exclusively for local fan speed control.
#ifndef FAN_ENC_SUPPRESS_HID
#define FAN_ENC_SUPPRESS_HID 0
#endif

// -----------------------------------------------------------------------------
// Pin Definitions
// -----------------------------------------------------------------------------
constexpr uint8_t PIN_BTN_7MM_1 = 4;
constexpr uint8_t PIN_BTN_7MM_2 = 5;
constexpr uint8_t PIN_BTN_12MM  = 6;  // Deferred on Rev 2 build; INPUT_PULLUP keeps idle HIGH

constexpr uint8_t PIN_ENC1_CLK  = 7;
constexpr uint8_t PIN_ENC1_DT   = 8;
constexpr uint8_t PIN_ENC1_SW   = 9;

constexpr uint8_t PIN_ENC2_CLK  = 10;
constexpr uint8_t PIN_ENC2_DT   = 11;
constexpr uint8_t PIN_ENC2_SW   = 12;

constexpr uint8_t PIN_FAN_PWM_RESERVED = 13;  // Reserved for future fan PWM driver

constexpr uint8_t PIN_LED_RED   = A0;
constexpr uint8_t PIN_LED_BLUE  = A1;

// -----------------------------------------------------------------------------
// OLED & Fan Configuration
// -----------------------------------------------------------------------------
constexpr uint8_t  OLED_I2C_ADDR       = 0x3C;
constexpr uint32_t OLED_I2C_CLOCK_HZ   = 200000UL;   // 200 kHz: strong breadboard margin
constexpr uint32_t OLED_I2C_TIMEOUT_US = 6000UL;     // 6 ms TWI timeout prevents lockups
constexpr unsigned long OLED_MIN_REFRESH_MS = 60UL;  // <= ~16.7 Hz max refresh

// Subtle 1X "SYNC" tag on the top-right of row 0 (cols 102..125, flush with row 1 bar).
constexpr uint8_t OLED_SYNC_TAG_COL       = 102;
constexpr uint8_t OLED_SYNC_TAG_ROW       = 0;

// Large 2X X11fixed7x14B readout ("OFF ", "5%  ", "50% ", "100%") occupies
// cols 6..61 (4 chars * 14 px) on rows 3..6 (ink y = 28..47, center y = 37.5).
constexpr uint8_t OLED_VALUE_COL          = 6;
constexpr uint8_t OLED_VALUE_ROW          = 3;
constexpr uint8_t OLED_VALUE_CHAR_W       = 14;  // (6 px glyph + 1 px spacing) * 2X
constexpr uint8_t OLED_VALUE_CHARS        = 4;

// 28x28 spinning fan blade icon placed to the right of the 2X readout on rows 3..6
// (cols 92..119, y = 24..51, exact center y = 37.5; 8 px outer margins, 30 px gap).
constexpr uint8_t OLED_FAN_ICON_COL       = 92;
constexpr uint8_t OLED_FAN_ICON_ROW       = 3;
constexpr uint8_t OLED_FAN_ICON_WIDTH     = 28;
constexpr uint8_t OLED_FAN_ICON_PAGES     = 4;
constexpr uint8_t OLED_FAN_ICON_FRAMES    = 4;
constexpr unsigned long FAN_ANIM_MIN_INTERVAL_MS = OLED_MIN_REFRESH_MS;  // 60 ms at 100%
constexpr unsigned long FAN_ANIM_MAX_INTERVAL_MS = 500UL;                // 500 ms at 1%

constexpr uint8_t FAN_MIN_PCT          = 0;
constexpr uint8_t FAN_MAX_PCT          = 100;
constexpr uint8_t FAN_STEP_PCT         = 5;
constexpr uint8_t FAN_DEFAULT_ON_PCT   = 50;

// -----------------------------------------------------------------------------
// Timing & Encoder Tuning
// -----------------------------------------------------------------------------
constexpr unsigned long SERIAL_BAUD       = 115200UL;
constexpr unsigned long DEBOUNCE_MS       = 20UL;  // 15-20 ms button debounce
constexpr unsigned long ENCODER_PULSE_MS  = 50UL;  // HID pulse width for iRacing
constexpr unsigned long ENCODER_GAP_MS    = 20UL;  // Release gap between pulses
constexpr unsigned long STARTUP_BLINK_MS  = 250UL;

// Set to -1 if CW/CCW reads inverted on your physical KY-040 modules.
constexpr int8_t ENC1_DIRECTION   = -1;
constexpr int8_t ENC2_DIRECTION   = -1;
constexpr int8_t EDGES_PER_DETENT = 4;

// -----------------------------------------------------------------------------
// USB HID Button Indices (0-based)
// -----------------------------------------------------------------------------
constexpr uint8_t HID_BUTTON_COUNT = 9;

constexpr uint8_t HID_BTN_1      = 0;
constexpr uint8_t HID_BTN_2      = 1;
constexpr uint8_t HID_BTN_3      = 2;
constexpr uint8_t HID_ENC1_SW    = 3;
constexpr uint8_t HID_ENC2_SW    = 4;
constexpr uint8_t HID_ENC1_CW    = 5;
constexpr uint8_t HID_ENC1_CCW   = 6;
constexpr uint8_t HID_ENC2_CW    = 7;
constexpr uint8_t HID_ENC2_CCW   = 8;

// -----------------------------------------------------------------------------
// Global Peripheral Instances & Rev 2 State
// -----------------------------------------------------------------------------
SSD1306AsciiWire oled;
bool oledPresent = false;

Joystick_ Joystick(
  JOYSTICK_DEFAULT_REPORT_ID,
  JOYSTICK_TYPE_GAMEPAD,
  HID_BUTTON_COUNT,
  0,                          // Hat switch count
  false, false, false,        // X, Y, Z axes
  false, false, false,        // Rx, Ry, Rz axes
  false, false,               // Rudder, Throttle
  false, false, false         // Accelerator, Brake, Steering
);

uint8_t fanSpeedPct       = FAN_MIN_PCT;        // Boots OFF (0%)
uint8_t lastNonZeroFanPct = FAN_DEFAULT_ON_PCT; // Restored if toggled ON from 0%
bool redLedLatched        = false;
bool blueLedOn            = false;              // Mirrors fanSpeedPct > 0

bool oledValueDirty       = false;
bool oledFanIconDirty     = false;
bool oledSyncTagDirty     = false;
bool oledValueRanLast     = false;              // Alternates value/icon during fast ramps
bool lastOledSyncTag      = false;
uint8_t fanAnimFrame      = 0;                  // 0..OLED_FAN_ICON_FRAMES-1
uint8_t oledFanDrawFrame  = 0;                  // Latched frame for incremental 4-page draw
uint8_t oledFanDrawPage   = OLED_FAN_ICON_PAGES;
char oledValueLast[OLED_VALUE_CHARS]   = {0, 0, 0, 0};
char oledValueTarget[OLED_VALUE_CHARS] = {0, 0, 0, 0};
uint8_t oledValueCharIdx  = OLED_VALUE_CHARS;
bool serialFanSynced      = false;              // True once valid FAN:* received while connected
unsigned long lastOledRefreshMs = 0UL;
unsigned long lastFanAnimMs     = 0UL;

constexpr uint8_t SERIAL_CMD_BUF_SIZE = 24;
char serialCmdBuf[SERIAL_CMD_BUF_SIZE];
uint8_t serialCmdLen      = 0;
bool serialCmdOverflow    = false;

// -----------------------------------------------------------------------------
// Non-Blocking Serial State Helpers
// -----------------------------------------------------------------------------
// IMPORTANT: On ATmega32U4 (AVR core CDC.cpp), Serial_::operator bool()
// executes a hardcoded delay(10). Polling it in loop() caps loop() to 100 Hz,
// adding button lag and dropping KY-040 quadrature edges. Checking Serial.dtr()
// reads USB lineState bit 0 directly with zero delay and avoids Windows
// usbser.sys leaving RTS latched HIGH after a host closes the COM port.
inline bool isSerialConnected() {
  return Serial.dtr();
}

// Guard USB CDC TX writes so a write-only host (e.g. SimHub Custom Serial
// Device) that never reads incoming replies can never fill the 64-byte TX
// endpoint and trigger AVR's 250 ms USB_Send() timeout.
inline bool canWriteSerial() {
  return isSerialConnected() && (Serial.availableForWrite() >= 24);
}

// -----------------------------------------------------------------------------
// Debounced Momentary Button (INPUT_PULLUP, active LOW)
// -----------------------------------------------------------------------------
struct DebouncedButton {
  uint8_t pin;
  uint8_t hidIndex;
  const char* label;
  bool rawPressed;
  bool stablePressed;
  unsigned long lastChangeMs;

  void begin(uint8_t buttonPin, uint8_t hidButton, const char* name) {
    pin = buttonPin;
    hidIndex = hidButton;
    label = name;
    pinMode(pin, INPUT_PULLUP);
    bool initial = (digitalRead(pin) == LOW);
    rawPressed = initial;
    stablePressed = initial;
    lastChangeMs = millis();
  }

  // Returns true when debounced state changed.
  bool update(unsigned long nowMs) {
    bool reading = (digitalRead(pin) == LOW);
    if (reading != rawPressed) {
      rawPressed = reading;
      lastChangeMs = nowMs;
    }

    if (rawPressed != stablePressed && (nowMs - lastChangeMs) >= DEBOUNCE_MS) {
      stablePressed = rawPressed;
      return true;
    }
    return false;
  }
};

// -----------------------------------------------------------------------------
// KY-040 Quadrature Encoder + Non-Blocking HID Pulse Queue
// -----------------------------------------------------------------------------
enum EncoderPulsePhase {
  PHASE_IDLE = 0,
  PHASE_PRESSED = 1,
  PHASE_GAP = 2
};

struct RotaryEncoder {
  static constexpr uint8_t QUEUE_CAPACITY = 4;

  uint8_t clkPin;
  uint8_t dtPin;
  uint8_t cwHidIndex;
  uint8_t ccwHidIndex;
  int8_t direction;
  const char* label;

  uint8_t prevState;
  uint8_t restState;
  int8_t edgeAccum;

  int8_t queue[QUEUE_CAPACITY];
  uint8_t qHead;
  uint8_t qCount;

  uint8_t phase;
  int8_t activeDir;           // +1 = CW, -1 = CCW, 0 = none
  unsigned long phaseStartMs;

  uint8_t readAB() const {
    return (static_cast<uint8_t>(digitalRead(clkPin)) << 1) |
           static_cast<uint8_t>(digitalRead(dtPin));
  }

  void begin(uint8_t clk, uint8_t dt, uint8_t cwHid, uint8_t ccwHid,
             int8_t dirSign, const char* name) {
    clkPin = clk;
    dtPin = dt;
    cwHidIndex = cwHid;
    ccwHidIndex = ccwHid;
    direction = dirSign;
    label = name;

    pinMode(clkPin, INPUT_PULLUP);
    pinMode(dtPin, INPUT_PULLUP);

    restState = readAB();
    prevState = restState;
    edgeAccum = 0;

    qHead = 0;
    qCount = 0;
    phase = PHASE_IDLE;
    activeDir = 0;
    phaseStartMs = millis();
  }

  void enqueue(int8_t dir) {
    if (qCount < QUEUE_CAPACITY) {
      uint8_t tail = (qHead + qCount) % QUEUE_CAPACITY;
      queue[tail] = dir;
      ++qCount;
    }
  }

  // Poll quadrature pins; returns +1 (CW), -1 (CCW), or 0 (no complete detent).
  int8_t pollDetent() {
    static const int8_t kQuadTable[16] = {
       0,  1, -1,  0,
      -1,  0,  0,  1,
       1,  0,  0, -1,
       0, -1,  1,  0
    };

    uint8_t ab = readAB();
    if (ab == prevState) {
      return 0;
    }

    if ((ab ^ prevState) == 3) {
      // Missed edge / bounce glitch: reset partial count cleanly.
      edgeAccum = 0;
    } else {
      edgeAccum += direction * kQuadTable[(prevState << 2) | ab];
    }
    prevState = ab;

    // Emit one detent step when returning to resting state after full cycle.
    if (ab != restState) {
      return 0;
    }

    int8_t edges = edgeAccum;
    edgeAccum = 0;

    if (edges >= EDGES_PER_DETENT) {
      return 1;
    }
    if (edges <= -EDGES_PER_DETENT) {
      return -1;
    }
    return 0;
  }

  // Updates encoder polling and pulse state machine.
  // Outputs detentStepOut (+1 CW, -1 CCW, 0 none) and HID button states.
  // Returns true if HID button state changed.
  bool update(unsigned long nowMs, bool emitHid,
              int8_t& detentStepOut, bool& hidCwOut, bool& hidCcwOut) {
    int8_t step = pollDetent();
    detentStepOut = step;

    if (step != 0) {
      if (emitHid) {
        enqueue(step);
      }
      if (canWriteSerial()) {
        Serial.print(label);
        Serial.println(step > 0 ? F(" -> CW") : F(" -> CCW"));
      }
    }

    if (!emitHid) {
      hidCwOut = false;
      hidCcwOut = false;
      return false;
    }

    bool hidChanged = false;

    if (phase == PHASE_PRESSED) {
      if ((nowMs - phaseStartMs) >= ENCODER_PULSE_MS) {
        activeDir = 0;
        phase = PHASE_GAP;
        phaseStartMs = nowMs;
        hidChanged = true;
      }
    } else if (phase == PHASE_GAP) {
      if ((nowMs - phaseStartMs) >= ENCODER_GAP_MS) {
        phase = PHASE_IDLE;
      }
    }

    if (phase == PHASE_IDLE && qCount > 0) {
      activeDir = queue[qHead];
      qHead = (qHead + 1) % QUEUE_CAPACITY;
      --qCount;
      phase = PHASE_PRESSED;
      phaseStartMs = nowMs;
      hidChanged = true;
    }

    hidCwOut = (activeDir > 0);
    hidCcwOut = (activeDir < 0);
    return hidChanged;
  }
};

// -----------------------------------------------------------------------------
// Controls Array
// -----------------------------------------------------------------------------
constexpr uint8_t DIRECT_BUTTON_COUNT = 5;
DebouncedButton buttons[DIRECT_BUTTON_COUNT];

constexpr uint8_t IDX_BTN_1    = 0;
constexpr uint8_t IDX_BTN_2    = 1;
constexpr uint8_t IDX_BTN_3    = 2;
constexpr uint8_t IDX_ENC1_SW  = 3;
constexpr uint8_t IDX_ENC2_SW  = 4;

constexpr uint8_t ENCODER_COUNT = 2;
RotaryEncoder encoders[ENCODER_COUNT];

constexpr uint8_t IDX_ENC_1 = 0;
constexpr uint8_t IDX_ENC_2 = 1;

// -----------------------------------------------------------------------------
// Fan Control & Serial Protocol Helpers
// -----------------------------------------------------------------------------
void printFanState() {
  if (!canWriteSerial()) {
    return;
  }
  if (fanSpeedPct == 0) {
    Serial.println(F("FAN:OFF"));
  } else {
    Serial.print(F("FAN:"));
    Serial.println(fanSpeedPct);
  }
}

void syncFanLed() {
  bool fanOn = (fanSpeedPct > 0);
  if (fanOn != blueLedOn) {
    blueLedOn = fanOn;
    digitalWrite(PIN_LED_BLUE, blueLedOn ? HIGH : LOW);
    if (canWriteSerial()) {
      Serial.println(blueLedOn ? F("BLUE LED (A1) -> ON")
                               : F("BLUE LED (A1) -> OFF"));
    }
  }
}

// Returns true if fanSpeedPct actually changed.
bool setFanSpeed(uint8_t newPct) {
  if (newPct > FAN_MAX_PCT) {
    newPct = FAN_MAX_PCT;
  }
  if (newPct > 0) {
    lastNonZeroFanPct = newPct;
  }
  if (newPct != fanSpeedPct) {
    bool wasOff = (fanSpeedPct == 0);
    fanSpeedPct = newPct;
    oledValueDirty = true;
    if (fanSpeedPct == 0) {
      if (fanAnimFrame != 0) {
        fanAnimFrame = 0;
        oledFanIconDirty = true;
      } else {
        oledFanIconDirty = false;
      }
    } else if (wasOff) {
      // Advance on the next OLED slot so starting from OFF feels immediate even at low %.
      fanAnimFrame = static_cast<uint8_t>((fanAnimFrame + 1U) % OLED_FAN_ICON_FRAMES);
      oledFanIconDirty = true;
    }
    syncFanLed();
    return true;
  }
  return false;
}

void adjustFanSpeedByStep(int8_t detentStep) {
  int16_t candidate = static_cast<int16_t>(fanSpeedPct) +
                      static_cast<int16_t>(detentStep) * static_cast<int16_t>(FAN_STEP_PCT);
  if (candidate < static_cast<int16_t>(FAN_MIN_PCT)) {
    candidate = static_cast<int16_t>(FAN_MIN_PCT);
  } else if (candidate > static_cast<int16_t>(FAN_MAX_PCT)) {
    candidate = static_cast<int16_t>(FAN_MAX_PCT);
  }
  setFanSpeed(static_cast<uint8_t>(candidate));
  printFanState();
}

void toggleFanPower() {
  if (fanSpeedPct == 0) {
    setFanSpeed(lastNonZeroFanPct > 0 ? lastNonZeroFanPct : FAN_DEFAULT_ON_PCT);
  } else {
    lastNonZeroFanPct = fanSpeedPct;
    setFanSpeed(0);
  }
  printFanState();
}

void handleSerialCommand(char* line) {
  while (*line == ' ' || *line == '\t') {
    ++line;
  }

  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  for (size_t i = 0; i < len; ++i) {
    if (line[i] >= 'a' && line[i] <= 'z') {
      line[i] = static_cast<char>(line[i] - ('a' - 'A'));
    }
  }

  if (strncmp(line, "FAN:", 4) != 0) {
    if (canWriteSerial()) {
      Serial.println(F("ERR:CMD"));
    }
    return;
  }

  const char* arg = line + 4;
  if (strcmp(arg, "?") == 0) {
    printFanState();
    return;
  }

  if (strcmp(arg, "OFF") == 0) {
    serialFanSynced = true;
    if (setFanSpeed(0)) {
      printFanState();
    }
    return;
  }

  if (*arg == '\0') {
    if (canWriteSerial()) {
      Serial.println(F("ERR:FAN"));
    }
    return;
  }

  uint16_t parsed = 0;
  for (const char* p = arg; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') {
      if (canWriteSerial()) {
        Serial.println(F("ERR:FAN"));
      }
      return;
    }
    parsed = parsed * 10U + static_cast<uint16_t>(*p - '0');
    if (parsed > FAN_MAX_PCT) {
      if (canWriteSerial()) {
        Serial.println(F("ERR:FAN"));
      }
      return;
    }
  }

  serialFanSynced = true;
  if (setFanSpeed(static_cast<uint8_t>(parsed))) {
    printFanState();
  }
}

void pollSerialCommands() {
  // Process at most 1 byte per loop() iteration so quadrature polling stays responsive.
  if (Serial.available() <= 0) {
    return;
  }

  int raw = Serial.read();
  if (raw < 0) {
    return;
  }
  char c = static_cast<char>(raw);

  if (c == '\r' || c == '\n') {
    if (!serialCmdOverflow && serialCmdLen > 0) {
      serialCmdBuf[serialCmdLen] = '\0';
      handleSerialCommand(serialCmdBuf);
    }
    serialCmdLen = 0;
    serialCmdOverflow = false;
    return;
  }

  if (serialCmdOverflow) {
    return;
  }

  if (serialCmdLen < (SERIAL_CMD_BUF_SIZE - 1)) {
    serialCmdBuf[serialCmdLen++] = c;
  } else {
    serialCmdOverflow = true;
  }
}

// -----------------------------------------------------------------------------
// OLED Helpers (Sliced Partial Redraw, Rate-Limited, 200 kHz I2C + Timeout Recovery)
// -----------------------------------------------------------------------------
// 28x28 4-blade curved impeller frames in SSD1306 vertical-page format (PROGMEM: 448 B Flash, 0 B SRAM).
// Each frame rotates 22.5 deg CW (90 deg 4-blade symmetry -> smooth continuous clockwise spin).
static const uint8_t kFanIconFrames[OLED_FAN_ICON_FRAMES][OLED_FAN_ICON_PAGES][OLED_FAN_ICON_WIDTH] PROGMEM = {
  { // Frame 0 (0.0 deg CW — also used as static idle icon when OFF)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0E, 0x3F, 0xFF,
      0xFE, 0xFE, 0xF8, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 0xC0, 0xF0, 0xF0, 0xF8, 0xFC, 0xFC, 0x7C, 0x7C, 0x7C, 0x3C, 0x7C, 0xF8, 0xF8, 0x9D,
      0x9F, 0xFF, 0xFF, 0xE7, 0xC0, 0xE0, 0xE0, 0xE0, 0xF0, 0xF0, 0xF8, 0xF8, 0xF8, 0x30 },
    { 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE, 0xFF, 0xFF, 0xFF,
      0xFB, 0xC1, 0x01, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x01, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x07,
      0x0F, 0x0F, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
  },
  { // Frame 1 (22.5 deg CW)
    { 0x00, 0x00, 0x00, 0x00, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x80, 0xFE, 0xFE, 0xFE, 0xFC, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 0x00, 0x0E, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x1F, 0x1F, 0x1F, 0xFF, 0xFE, 0xFC, 0x9C,
      0x9C, 0xFF, 0xFF, 0xFF, 0x8F, 0x87, 0x83, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFC, 0xFE, 0xFF, 0xFF, 0xFF, 0x1F, 0x03,
      0x03, 0x03, 0x07, 0x0F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x0F, 0x0F, 0x07, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x07, 0x07, 0x07, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
  },
  { // Frame 2 (45.0 deg CW)
    { 0x00, 0x00, 0x00, 0xE0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xE0, 0xE0, 0xC0, 0xC0, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x80, 0xE0, 0xF8, 0xF8, 0xF8, 0xF0, 0x00, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x81, 0x83, 0xC3, 0xC7, 0xE7, 0xFF, 0xFF, 0x9F,
      0x9C, 0xF8, 0xF8, 0x7E, 0x3F, 0x3F, 0x1F, 0x1F, 0x07, 0x01, 0x00, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0xF8, 0xFE, 0xFF, 0xFF, 0x7F, 0x1F, 0x07, 0x01, 0x01, 0x03,
      0x0F, 0x3F, 0x3F, 0x7E, 0x7E, 0xFC, 0xFC, 0xF8, 0xF8, 0xF0, 0x70, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
  },
  { // Frame 3 (67.5 deg CW)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x1C, 0x3C, 0x7E, 0xFC, 0xFC, 0xF8, 0xF0,
      0xE0, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0xC0, 0x80, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x80, 0xC0, 0xE0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xFB, 0xFF, 0x9F,
      0x9F, 0xFF, 0xF8, 0xF0, 0xF8, 0xF8, 0xFC, 0xFE, 0x7F, 0x3F, 0x1F, 0x0F, 0x02, 0x00 },
    { 0x00, 0x04, 0x1F, 0x3F, 0x1F, 0x0F, 0x07, 0x03, 0x01, 0x01, 0x00, 0x01, 0x3F, 0x7F,
      0xFF, 0xFF, 0xFD, 0xF0, 0xE0, 0xC0, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x01, 0x03, 0x03, 0x07, 0x03, 0x03, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
  }
};

uint16_t getFanAnimIntervalMs(uint8_t pct) {
  // Scale blade angular speed linearly with fanSpeedPct:
  //   1% -> 500 ms, 5% -> 375 ms, 25% -> 176 ms, 50% -> 107 ms, 75% -> 76 ms, 100% -> 60 ms.
  uint16_t speedUnits = 12U + static_cast<uint16_t>((static_cast<uint16_t>(pct) * 88U) / 100U);
  uint16_t intervalMs = static_cast<uint16_t>(6000U / speedUnits);
  if (intervalMs < FAN_ANIM_MIN_INTERVAL_MS) {
    intervalMs = static_cast<uint16_t>(FAN_ANIM_MIN_INTERVAL_MS);
  } else if (intervalMs > FAN_ANIM_MAX_INTERVAL_MS) {
    intervalMs = static_cast<uint16_t>(FAN_ANIM_MAX_INTERVAL_MS);
  }
  return intervalMs;
}

void renderOledFanIconPage(uint8_t frameIdx, uint8_t page) {
  if (frameIdx >= OLED_FAN_ICON_FRAMES) {
    frameIdx = 0;
  }
  oled.setCursor(OLED_FAN_ICON_COL, OLED_FAN_ICON_ROW + page);
  for (uint8_t col = 0; col < (OLED_FAN_ICON_WIDTH - 1); ++col) {
    oled.ssd1306WriteRamBuf(pgm_read_byte(&kFanIconFrames[frameIdx][page][col]));
  }
  // Final byte uses ssd1306WriteRam() to flush the buffered Wire transaction immediately.
  oled.ssd1306WriteRam(
    pgm_read_byte(&kFanIconFrames[frameIdx][page][OLED_FAN_ICON_WIDTH - 1]));
}

void formatOledFanValue(uint8_t pct, char out[OLED_VALUE_CHARS]) {
  if (pct == 0) {
    out[0] = 'O';
    out[1] = 'F';
    out[2] = 'F';
    out[3] = ' ';
  } else if (pct < 10) {
    out[0] = static_cast<char>('0' + pct);
    out[1] = '%';
    out[2] = ' ';
    out[3] = ' ';
  } else if (pct < 100) {
    out[0] = static_cast<char>('0' + (pct / 10));
    out[1] = static_cast<char>('0' + (pct % 10));
    out[2] = '%';
    out[3] = ' ';
  } else {
    out[0] = '1';
    out[1] = '0';
    out[2] = '0';
    out[3] = '%';
  }
}

void renderOledSyncTag(bool synced) {
  oled.setFont(Adafruit5x7);
  oled.set1X();
  oled.setCursor(OLED_SYNC_TAG_COL, OLED_SYNC_TAG_ROW);
  oled.print(synced ? F("SYNC") : F("    "));
}

void renderOledFanValueChar(uint8_t idx) {
  oled.setFont(X11fixed7x14B);
  oled.set2X();
  oled.setCursor(OLED_VALUE_COL + static_cast<uint8_t>(idx * OLED_VALUE_CHAR_W),
                 OLED_VALUE_ROW);
  oled.write(static_cast<uint8_t>(oledValueTarget[idx]));
  oledValueLast[idx] = oledValueTarget[idx];
}

void recoverOledI2cBus() {
  Wire.end();

  // I2C bus-clear (up to 9 SCL pulses) to release an SSD1306 holding SDA low.
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);
  for (uint8_t i = 0; i < 9; ++i) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
    if (digitalRead(SDA) == HIGH) {
      break;
    }
  }

  // Generate a clean STOP condition (SDA rising while SCL is HIGH).
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(SDA, HIGH);
  delayMicroseconds(10);
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);

  Wire.begin();
  Wire.setWireTimeout(OLED_I2C_TIMEOUT_US, true);
  Wire.setClock(OLED_I2C_CLOCK_HZ);
  Wire.clearWireTimeoutFlag();
}

void handleOledI2cTimeout(unsigned long nowMs, bool retryValue, bool retryIcon) {
  recoverOledI2cBus();
  oledValueCharIdx = OLED_VALUE_CHARS;
  oledFanDrawPage = OLED_FAN_ICON_PAGES;
  if (retryValue) {
    for (uint8_t i = 0; i < OLED_VALUE_CHARS; ++i) {
      oledValueLast[i] = 0;
    }
    oledValueDirty = true;
  }
  if (retryIcon) {
    oledFanIconDirty = true;
    lastFanAnimMs = nowMs;
  }
  lastOledRefreshMs = nowMs;
  if (canWriteSerial()) {
    Serial.println(F("OLED I2C TIMEOUT -> RECOVERED"));
  }
}

void initOledDisplay() {
  Wire.begin();
  // Note: arduino:avr's Wire.h provides setWireTimeout() without defining WIRE_HAS_TIMEOUT.
  // Calling it unconditionally prevents infinite TWI waits on breadboard I2C glitches.
  Wire.setWireTimeout(OLED_I2C_TIMEOUT_US, true);
  Wire.setClock(OLED_I2C_CLOCK_HZ);
  Wire.clearWireTimeoutFlag();

  Wire.beginTransmission(OLED_I2C_ADDR);
  oledPresent = (Wire.endTransmission() == 0);

  if (!oledPresent) {
    return;
  }

  oled.begin(&Adafruit128x64, OLED_I2C_ADDR);
  oled.clear();

  // Static header drawn once at boot (rows 0..1, 1X Adafruit5x7).
  oled.setFont(Adafruit5x7);
  oled.set1X();
  oled.setCursor(0, 0);
  oled.print(F("STATIC WIND"));

  oled.setCursor(0, 1);
  oled.print(F("---------------------"));

  // Initial large 2X value readout ("OFF ") and static upright 28x28 fan icon.
  formatOledFanValue(fanSpeedPct, oledValueTarget);
  for (uint8_t i = 0; i < OLED_VALUE_CHARS; ++i) {
    renderOledFanValueChar(i);
  }
  fanAnimFrame = 0;
  for (uint8_t page = 0; page < OLED_FAN_ICON_PAGES; ++page) {
    renderOledFanIconPage(fanAnimFrame, page);
  }

  oledValueDirty = false;
  oledFanIconDirty = false;
  oledSyncTagDirty = false;
  oledValueRanLast = false;
  lastOledSyncTag = false;
  oledValueCharIdx = OLED_VALUE_CHARS;
  oledFanDrawPage = OLED_FAN_ICON_PAGES;
  lastOledRefreshMs = millis();
  lastFanAnimMs = lastOledRefreshMs;
}

void updateOled(unsigned long nowMs) {
  if (!oledPresent) {
    return;
  }

  if (serialFanSynced != lastOledSyncTag) {
    lastOledSyncTag = serialFanSynced;
    oledSyncTagDirty = true;
  }

  // Continue any in-progress sliced redraw (1 changed char or 1 icon page per loop()
  // keeps peak I2C blocking low so KY-040 quadrature polling never drops edges).
  if (oledValueCharIdx < OLED_VALUE_CHARS) {
    while (oledValueCharIdx < OLED_VALUE_CHARS &&
           oledValueTarget[oledValueCharIdx] == oledValueLast[oledValueCharIdx]) {
      ++oledValueCharIdx;
    }
    if (oledValueCharIdx < OLED_VALUE_CHARS) {
      renderOledFanValueChar(oledValueCharIdx);
      ++oledValueCharIdx;
    }
    if (Wire.getWireTimeoutFlag()) {
      handleOledI2cTimeout(nowMs, true, false);
      return;
    }
    if (oledValueCharIdx >= OLED_VALUE_CHARS) {
      lastOledRefreshMs = nowMs;
    }
    return;
  }

  if (oledFanDrawPage < OLED_FAN_ICON_PAGES) {
    renderOledFanIconPage(oledFanDrawFrame, oledFanDrawPage);
    ++oledFanDrawPage;
    if (Wire.getWireTimeoutFlag()) {
      handleOledI2cTimeout(nowMs, false, true);
      return;
    }
    if (oledFanDrawPage >= OLED_FAN_ICON_PAGES) {
      lastOledRefreshMs = nowMs;
      lastFanAnimMs = nowMs;
    }
    return;
  }

  // Advance animation frame when fan is running.
  if (fanSpeedPct > 0 && !oledFanIconDirty) {
    if ((nowMs - lastFanAnimMs) >= getFanAnimIntervalMs(fanSpeedPct)) {
      fanAnimFrame = static_cast<uint8_t>((fanAnimFrame + 1U) % OLED_FAN_ICON_FRAMES);
      oledFanIconDirty = true;
    }
  }

  if (!oledValueDirty && !oledFanIconDirty && !oledSyncTagDirty) {
    return;
  }

  if ((nowMs - lastOledRefreshMs) < OLED_MIN_REFRESH_MS) {
    return;
  }

  if (oledSyncTagDirty) {
    renderOledSyncTag(lastOledSyncTag);
    if (Wire.getWireTimeoutFlag()) {
      handleOledI2cTimeout(nowMs, false, false);
      oledSyncTagDirty = true;
      return;
    }
    oledSyncTagDirty = false;
    lastOledRefreshMs = nowMs;
  } else if (oledValueDirty && (!oledFanIconDirty || !oledValueRanLast)) {
    formatOledFanValue(fanSpeedPct, oledValueTarget);
    oledValueDirty = false;
    oledValueRanLast = true;
    oledValueCharIdx = 0;
    while (oledValueCharIdx < OLED_VALUE_CHARS &&
           oledValueTarget[oledValueCharIdx] == oledValueLast[oledValueCharIdx]) {
      ++oledValueCharIdx;
    }
    if (oledValueCharIdx < OLED_VALUE_CHARS) {
      renderOledFanValueChar(oledValueCharIdx);
      ++oledValueCharIdx;
    }
    if (Wire.getWireTimeoutFlag()) {
      handleOledI2cTimeout(nowMs, true, false);
      return;
    }
    if (oledValueCharIdx >= OLED_VALUE_CHARS) {
      lastOledRefreshMs = nowMs;
    }
  } else if (oledFanIconDirty) {
    oledFanDrawFrame = fanAnimFrame;
    oledFanDrawPage = 0;
    oledFanIconDirty = false;
    oledValueRanLast = false;
    renderOledFanIconPage(oledFanDrawFrame, oledFanDrawPage);
    ++oledFanDrawPage;
    if (Wire.getWireTimeoutFlag()) {
      handleOledI2cTimeout(nowMs, false, true);
    }
  }
}

// -----------------------------------------------------------------------------
// Arduino Lifecycle
// -----------------------------------------------------------------------------
void setup() {
  // Non-blocking serial init for optional bench debugging & FAN:* commands.
  Serial.begin(SERIAL_BAUD);

  // LEDs: 250 ms startup sanity blink on A0 (Red) and A1 (Blue), then both OFF.
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_BLUE, HIGH);
  delay(STARTUP_BLINK_MS);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_LED_BLUE, LOW);
  redLedLatched = false;
  blueLedOn = false;

  // Direct momentary push buttons & encoder shaft switches (all INPUT_PULLUP).
  buttons[IDX_BTN_1].begin(PIN_BTN_7MM_1, HID_BTN_1,   "BTN1 (D4)");
  buttons[IDX_BTN_2].begin(PIN_BTN_7MM_2, HID_BTN_2,   "BTN2 (D5)");
  buttons[IDX_BTN_3].begin(PIN_BTN_12MM,  HID_BTN_3,   "BTN3 (D6)");
  buttons[IDX_ENC1_SW].begin(PIN_ENC1_SW, HID_ENC1_SW, "ENC1_SW (D9)");
  buttons[IDX_ENC2_SW].begin(PIN_ENC2_SW, HID_ENC2_SW, "ENC2_SW (D12)");

  // Rotary encoders.
  encoders[IDX_ENC_1].begin(PIN_ENC1_CLK, PIN_ENC1_DT, HID_ENC1_CW, HID_ENC1_CCW,
                            ENC1_DIRECTION, "ENC1 (D7/D8)");
  encoders[IDX_ENC_2].begin(PIN_ENC2_CLK, PIN_ENC2_DT, HID_ENC2_CW, HID_ENC2_CCW,
                            ENC2_DIRECTION, "ENC2 (D10/D11)");

  // Initialize OLED at 0x3C (boots showing OFF).
  initOledDisplay();

  // Start USB HID gamepad with manual sendState() on dirty updates.
  Joystick.begin(false);
  for (uint8_t i = 0; i < DIRECT_BUTTON_COUNT; ++i) {
    bool emitHid = true;
#if FAN_ENC_SUPPRESS_HID
    if (i == IDX_ENC2_SW) {
      emitHid = false;
    }
#endif
    Joystick.setButton(buttons[i].hidIndex,
                       (emitHid && buttons[i].stablePressed) ? 1 : 0);
  }
  Joystick.setButton(HID_ENC1_CW, 0);
  Joystick.setButton(HID_ENC1_CCW, 0);
  Joystick.setButton(HID_ENC2_CW, 0);
  Joystick.setButton(HID_ENC2_CCW, 0);
  Joystick.sendState();

  if (canWriteSerial()) {
    Serial.println(F("iRacing Button Box Rev 2 Ready"));
    Serial.print(F("OLED 0x3C: "));
    Serial.println(oledPresent ? F("OK") : F("NOT DETECTED"));
    printFanState();
  }
}

void loop() {
  const unsigned long nowMs = millis();
  bool hidDirty = false;

  // If USB serial host disconnects, return to standalone local Enc #2 fan control.
  if (serialFanSynced && !isSerialConnected()) {
    serialFanSynced = false;
  }

  // 1. Update direct push buttons & encoder SW pins.
  for (uint8_t i = 0; i < DIRECT_BUTTON_COUNT; ++i) {
    if (buttons[i].update(nowMs)) {
      bool emitHid = true;
#if FAN_ENC_SUPPRESS_HID
      if (i == IDX_ENC2_SW) {
        emitHid = false;
      }
#endif
      if (emitHid) {
        Joystick.setButton(buttons[i].hidIndex, buttons[i].stablePressed ? 1 : 0);
        hidDirty = true;
      }

      if (canWriteSerial()) {
        Serial.print(buttons[i].label);
        Serial.println(buttons[i].stablePressed ? F(" PRESSED") : F(" RELEASED"));
      }

      // Handle debounced press-edge actions (ENC1_SW Red LED latch & ENC2_SW fan mute/unmute).
      if (buttons[i].stablePressed) {
        if (i == IDX_ENC1_SW) {
          redLedLatched = !redLedLatched;
          digitalWrite(PIN_LED_RED, redLedLatched ? HIGH : LOW);
          if (canWriteSerial()) {
            Serial.println(redLedLatched ? F("RED LED (A0) -> ON")
                                         : F("RED LED (A0) -> OFF"));
          }
        } else if (i == IDX_ENC2_SW && !serialFanSynced) {
          toggleFanPower();
        }
      }
    }
  }

  // 2. Update KY-040 rotary encoders (quadrature polling + HID pulse outputs).
  for (uint8_t i = 0; i < ENCODER_COUNT; ++i) {
    bool emitHid = true;
#if FAN_ENC_SUPPRESS_HID
    if (i == IDX_ENC_2) {
      emitHid = false;
    }
#endif
    int8_t detentStep = 0;
    bool cwActive = false;
    bool ccwActive = false;

    if (encoders[i].update(nowMs, emitHid, detentStep, cwActive, ccwActive)) {
      Joystick.setButton(encoders[i].cwHidIndex, cwActive ? 1 : 0);
      Joystick.setButton(encoders[i].ccwHidIndex, ccwActive ? 1 : 0);
      hidDirty = true;
    }

    if (i == IDX_ENC_2 && detentStep != 0 && !serialFanSynced) {
      adjustFanSpeedByStep(detentStep);
    }
  }

  // 3. Push HID report only when button state changed.
  if (hidDirty) {
    Joystick.sendState();
  }

  // 4. Optional non-blocking Serial command parser (FAN:OFF, FAN:0..100, FAN:?).
  pollSerialCommands();

  // 5. Rate-limited, partial OLED redraw on value or connection/status changes.
  updateOled(nowMs);
}
