/*
 * iRacing USB HID Button Box — Baseline Prototype Firmware
 * Board:   Siyeenove Leonardo R3 (ATmega32U4, arduino:avr:leonardo)
 * Carrier: ElectroCookie Solderable Breadboard
 *
 * Pin Map:
 *   D2  -> OLED SDA (0.96" SSD1306, 128x64, I2C 0x3C)
 *   D3  -> OLED SCL
 *   D4  -> 7mm Momentary Button #1 (INPUT_PULLUP, other leg to GND)
 *   D5  -> 7mm Momentary Button #2 (INPUT_PULLUP, other leg to GND)
 *   D6  -> 12mm Momentary Button   (INPUT_PULLUP, other leg to GND)
 *   D7  -> KY-040 Encoder #1 CLK   (INPUT_PULLUP)
 *   D8  -> KY-040 Encoder #1 DT    (INPUT_PULLUP)
 *   D9  -> KY-040 Encoder #1 SW    (INPUT_PULLUP, closes to GND)
 *   D10 -> KY-040 Encoder #2 CLK   (INPUT_PULLUP)
 *   D11 -> KY-040 Encoder #2 DT    (INPUT_PULLUP)
 *   D12 -> KY-040 Encoder #2 SW    (INPUT_PULLUP, closes to GND)
 *   A0  -> 5mm LED #1 Anode        (Cathode -> 220/330 ohm resistor -> GND)
 *   A1  -> 5mm LED #2 Anode        (Cathode -> 220/330 ohm resistor -> GND)
 *
 * Wiring Notes:
 *   - Internal INPUT_PULLUP is enabled on all push buttons and encoder SW pins,
 *     so NO external 10k ohm pull-up resistors are needed.
 *   - Use 220 ohm series resistors on LEDs (or 330 ohm for extra-bright
 *     red/yellow/orange LEDs).
 *
 * USB HID Virtual Button Map (9 buttons, 0 axes, 0 hats):
 *   0 (Win #1): 7mm Push Button #1 (D4)   - Momentary
 *   1 (Win #2): 7mm Push Button #2 (D5)   - Momentary
 *   2 (Win #3): 12mm Push Button   (D6)   - Momentary
 *   3 (Win #4): Encoder #1 SW      (D9)   - Momentary
 *   4 (Win #5): Encoder #2 SW      (D12)  - Momentary
 *   5 (Win #6): Encoder #1 CW      (D7/8) - 50 ms pulse per detent
 *   6 (Win #7): Encoder #1 CCW     (D7/8) - 50 ms pulse per detent
 *   7 (Win #8): Encoder #2 CW      (D10/11) - 50 ms pulse per detent
 *   8 (Win #9): Encoder #2 CCW     (D10/11) - 50 ms pulse per detent
 */

#include <Wire.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>
#include <Joystick.h>

// -----------------------------------------------------------------------------
// Pin Definitions
// -----------------------------------------------------------------------------
constexpr uint8_t PIN_BTN_7MM_1 = 4;
constexpr uint8_t PIN_BTN_7MM_2 = 5;
constexpr uint8_t PIN_BTN_12MM  = 6;

constexpr uint8_t PIN_ENC1_CLK  = 7;
constexpr uint8_t PIN_ENC1_DT   = 8;
constexpr uint8_t PIN_ENC1_SW   = 9;

constexpr uint8_t PIN_ENC2_CLK  = 10;
constexpr uint8_t PIN_ENC2_DT   = 11;
constexpr uint8_t PIN_ENC2_SW   = 12;

constexpr uint8_t PIN_LED_1     = A0;
constexpr uint8_t PIN_LED_2     = A1;

// -----------------------------------------------------------------------------
// OLED Configuration
// -----------------------------------------------------------------------------
constexpr uint8_t OLED_I2C_ADDR = 0x3C;

// -----------------------------------------------------------------------------
// Timing & Encoder Tuning
// -----------------------------------------------------------------------------
constexpr unsigned long SERIAL_BAUD       = 115200UL;
constexpr unsigned long DEBOUNCE_MS       = 20UL;  // 15-20 ms button debounce
constexpr unsigned long ENCODER_PULSE_MS  = 50UL;  // HID pulse width for iRacing
constexpr unsigned long ENCODER_GAP_MS    = 20UL;  // Release gap between pulses
constexpr unsigned long STARTUP_BLINK_MS  = 250UL;

// Set to -1 if CW/CCW reads inverted on your physical KY-040 modules.
constexpr int8_t ENC1_DIRECTION   = 1;
constexpr int8_t ENC2_DIRECTION   = 1;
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
// Global Peripheral Instances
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
  // Returns true if HID button state changed.
  bool update(unsigned long nowMs, bool& hidCwOut, bool& hidCcwOut) {
    int8_t step = pollDetent();
    if (step != 0) {
      enqueue(step);
      if (Serial) {
        Serial.print(label);
        Serial.println(step > 0 ? F(" -> CW") : F(" -> CCW"));
      }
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

  bool isPulsing() const {
    return activeDir != 0;
  }
};

// -----------------------------------------------------------------------------
// Controls Array
// -----------------------------------------------------------------------------
constexpr uint8_t DIRECT_BUTTON_COUNT = 5;
DebouncedButton buttons[DIRECT_BUTTON_COUNT];

constexpr uint8_t ENCODER_COUNT = 2;
RotaryEncoder encoders[ENCODER_COUNT];

// -----------------------------------------------------------------------------
// OLED Helper
// -----------------------------------------------------------------------------
void initOledStaticDisplay() {
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  // Guard against I2C lockup if OLED is disconnected during bench testing.
  Wire.setWireTimeout(3000, true);
#endif
  Wire.setClock(100000UL);

  Wire.beginTransmission(OLED_I2C_ADDR);
  oledPresent = (Wire.endTransmission() == 0);

  if (!oledPresent) {
    return;
  }

  oled.begin(&Adafruit128x64, OLED_I2C_ADDR);
  oled.setFont(Adafruit5x7);
  oled.clear();

  // Static placeholder screen (fits comfortably inside 128x64):
  // Adafruit5x7 is 6 px/char at 1X (21 chars/line) and 12 px/char at 2X.
  oled.set1X();
  oled.setCursor(0, 0);
  oled.print(F("FAN SPEED"));

  oled.setCursor(0, 1);
  oled.print(F("---------------------"));

  oled.set2X();
  oled.setCursor(0, 3);
  oled.print(F("75%"));

  oled.set1X();
  oled.setCursor(0, 6);
  oled.print(F("STATIC: 75%"));

  oled.setCursor(0, 7);
  oled.print(F("HID: 9 BTN READY"));
}

// -----------------------------------------------------------------------------
// Arduino Lifecycle
// -----------------------------------------------------------------------------
void setup() {
  // Non-blocking serial init for optional bench debugging.
  Serial.begin(SERIAL_BAUD);

  // LEDs: startup blink sanity check, then LED 1 solid ON (ready), LED 2 activity.
  pinMode(PIN_LED_1, OUTPUT);
  pinMode(PIN_LED_2, OUTPUT);
  digitalWrite(PIN_LED_1, HIGH);
  digitalWrite(PIN_LED_2, HIGH);
  delay(STARTUP_BLINK_MS);
  digitalWrite(PIN_LED_1, LOW);
  digitalWrite(PIN_LED_2, LOW);
  delay(150);
  digitalWrite(PIN_LED_1, HIGH);

  // Direct momentary push buttons & encoder shaft switches (all INPUT_PULLUP).
  buttons[0].begin(PIN_BTN_7MM_1, HID_BTN_1,   "BTN1 (D4)");
  buttons[1].begin(PIN_BTN_7MM_2, HID_BTN_2,   "BTN2 (D5)");
  buttons[2].begin(PIN_BTN_12MM,  HID_BTN_3,   "BTN3 (D6)");
  buttons[3].begin(PIN_ENC1_SW,   HID_ENC1_SW, "ENC1_SW (D9)");
  buttons[4].begin(PIN_ENC2_SW,   HID_ENC2_SW, "ENC2_SW (D12)");

  // Rotary encoders.
  encoders[0].begin(PIN_ENC1_CLK, PIN_ENC1_DT, HID_ENC1_CW, HID_ENC1_CCW,
                    ENC1_DIRECTION, "ENC1 (D7/D8)");
  encoders[1].begin(PIN_ENC2_CLK, PIN_ENC2_DT, HID_ENC2_CW, HID_ENC2_CCW,
                    ENC2_DIRECTION, "ENC2 (D10/D11)");

  // OLED static display at 0x3C.
  initOledStaticDisplay();

  // Start USB HID gamepad with manual sendState() on dirty updates.
  Joystick.begin(false);
  for (uint8_t i = 0; i < DIRECT_BUTTON_COUNT; ++i) {
    Joystick.setButton(buttons[i].hidIndex, buttons[i].stablePressed ? 1 : 0);
  }
  Joystick.setButton(HID_ENC1_CW, 0);
  Joystick.setButton(HID_ENC1_CCW, 0);
  Joystick.setButton(HID_ENC2_CW, 0);
  Joystick.setButton(HID_ENC2_CCW, 0);
  Joystick.sendState();

  if (Serial) {
    Serial.println(F("iRacing Button Box Proto Ready"));
    Serial.print(F("OLED 0x3C: "));
    Serial.println(oledPresent ? F("OK") : F("NOT DETECTED"));
  }
}

void loop() {
  const unsigned long nowMs = millis();
  bool hidDirty = false;
  bool anyActivity = false;

  // 1. Update direct push buttons & encoder SW pins.
  for (uint8_t i = 0; i < DIRECT_BUTTON_COUNT; ++i) {
    if (buttons[i].update(nowMs)) {
      Joystick.setButton(buttons[i].hidIndex, buttons[i].stablePressed ? 1 : 0);
      hidDirty = true;

      if (Serial) {
        Serial.print(buttons[i].label);
        Serial.println(buttons[i].stablePressed ? F(" PRESSED") : F(" RELEASED"));
      }
    }
    if (buttons[i].stablePressed) {
      anyActivity = true;
    }
  }

  // 2. Update KY-040 rotary encoders and momentary HID pulse outputs.
  for (uint8_t i = 0; i < ENCODER_COUNT; ++i) {
    bool cwActive = false;
    bool ccwActive = false;
    if (encoders[i].update(nowMs, cwActive, ccwActive)) {
      Joystick.setButton(encoders[i].cwHidIndex, cwActive ? 1 : 0);
      Joystick.setButton(encoders[i].ccwHidIndex, ccwActive ? 1 : 0);
      hidDirty = true;
    }
    if (encoders[i].isPulsing()) {
      anyActivity = true;
    }
  }

  // 3. Push HID report only when button state changed.
  if (hidDirty) {
    Joystick.sendState();
  }

  // 4. Mirror live button/encoder activity on LED 2 (A1); LED 1 (A0) stays solid ON.
  digitalWrite(PIN_LED_2, anyActivity ? HIGH : LOW);
}
