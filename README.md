# iRacing Button Box

Prototype USB HID button box for iRacing built on a **Siyeenove Leonardo R3 (ATmega32U4)** mounted on an **ElectroCookie solderable breadboard**.

## Hardware Overview

- **Controller:** Arduino Leonardo R3 compatible (ATmega32U4, native USB HID)
- **Display:** 0.96" I2C OLED (SSD1306, 128x64, address `0x3C`) on `D2` (`SDA`) / `D3` (`SCL`)
- **Push Buttons:** 2x 7mm momentary (`D4`, `D5`) + 1x 12mm momentary (`D6`) using internal `INPUT_PULLUP` (no external 10kΩ pull-ups required)
- **Rotary Encoders:** 2x KY-040 encoders (`D7`/`D8`/`D9` and `D10`/`D11`/`D12`) with quadrature detent decoding and `INPUT_PULLUP` on `SW`
- **Status LEDs:** 2x 5mm standard LEDs on `A0` and `A1` with **220Ω** series resistors to `GND` (or **330Ω** for extra-bright red/yellow/orange LEDs)

See [docs/pinout.md](docs/pinout.md) for the complete pin map, resistor notes, and 9-button USB HID mapping.

## Repository Structure

```text
iracing-button-box/
├── AGENTS.md                                       # Local/review workflow & engineering rules
├── README.md
├── docs/
│   └── pinout.md                                   # Complete hardware pinout & HID button map
└── firmware/
    └── iracing_button_box_proto/
        └── iracing_button_box_proto.ino            # Baseline prototype sketch
```

## Software & Libraries

- **Board Core:** `arduino:avr` (`arduino:avr:leonardo`)
- **Required Libraries:**
  - `Joystick` (`MHeironimus/ArduinoJoystickLibrary`, v2.1.1) — native USB HID gamepad output (9 virtual buttons)
  - `SSD1306Ascii` (`greiman/SSD1306Ascii`, v1.3.5) — lightweight `SSD1306AsciiWire` text-only OLED driver for minimal SRAM usage

## Building & Uploading

### Arduino IDE
1. Open `firmware/iracing_button_box_proto/iracing_button_box_proto.ino`.
2. Select **Tools → Board → Arduino AVR Boards → Arduino Leonardo**.
3. Select the Leonardo COM port under **Tools → Port**.
4. Click **Verify** to compile or **Upload** to flash.

### Arduino CLI (Bundled with Arduino IDE 2)
```powershell
$cli = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

# Compile
& $cli compile --fqbn arduino:avr:leonardo firmware/iracing_button_box_proto

# List connected boards / COM ports
& $cli board list

# Upload (replace COMx with detected Leonardo port)
& $cli upload -p COMx --fqbn arduino:avr:leonardo firmware/iracing_button_box_proto
```

## Serial Monitor

Open the Serial Monitor at **115200 baud** to observe boot diagnostics, debounced button presses/releases, and rotary encoder CW/CCW detents. Boot does **not** block waiting for `Serial`, so the button box works standalone on a sim rig without a terminal attached.
