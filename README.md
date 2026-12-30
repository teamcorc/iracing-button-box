# iRacing Button Box

Prototype USB HID button box for iRacing built on a **Siyeenove Leonardo R3 (ATmega32U4)** mounted on an **ElectroCookie solderable breadboard**.

![iRacing Button Box 3D Enclosure Render](docs/assets/enclosure-render.png)

## Hardware Overview

- **Controller:** Arduino Leonardo R3 compatible (ATmega32U4, native USB HID)
- **Display:** 0.96" I2C OLED (SSD1306, 128x64, address `0x3C`, onboard `662K` 3.3V regulator powered on the 5V rail) on `D2` (`SDA`) / `D3` (`SCL`) at 200 kHz I2C
- **Push Buttons:** 2x 7mm momentary (`D4`, `D5`) + 1x 12mm momentary (`D6`, **deferred** on Rev 2 build) using internal `INPUT_PULLUP` (no external 10kΩ pull-ups required)
- **Rotary Encoders:** 2x KY-040 encoders (`D7`/`D8`/`D9` and `D10`/`D11`/`D12`) with quadrature detent decoding and `INPUT_PULLUP` on `SW`
- **Status LEDs:** 5mm **Red LED** on `A0` and 5mm **Blue LED** on `A1` with **220Ω** series resistors to `GND` (or **330Ω** for extra-bright red/yellow/orange LEDs)
- **Reserved Pin:** `D13` (`PIN_FAN_PWM_RESERVED`) is reserved for future fan driver PWM output

See [docs/pinout.md](docs/pinout.md) for the complete pin map, resistor notes, Rev 2 LED latch behavior, and 9-button USB HID mapping.

## Rev 2 Features

- **Fan Speed Control & OLED Readout:**
  - **Encoder #2 (`D10`/`D11`):** Adjusts `fanSpeedPct` in **5% steps**, clamped `0..100` (boots at `OFF` / `0%`).
  - **Encoder #2 `SW` (`D12`):** Toggles between `OFF` (`0%`) and the last non-zero speed (defaults to `50%` if toggled on from `0%`).
  - **HID Compatibility:** Keeps all 9 USB HID buttons active (including Encoder #2 `SW` = Win #5, `CW` = Win #8, `CCW` = Win #9) unless `#define FAN_ENC_SUPPRESS_HID 1` is set at compile time (default `0`).
  - **Host Sync (SimHub):** Once a valid `FAN:OFF` or `FAN:0..100` command arrives over USB serial, the firmware enters host-synced mode (showing a compact `SYNC` badge at the top-right of the `STATIC WIND` header) so the OLED and Blue LED (`A1`) track SimHub exclusively without local `±5%` counter drift; disconnecting serial (`Serial.dtr()` low) automatically clears `SYNC` and restores standalone local Encoder #2 control.
  - **Clean Large OLED Layout & Fan Animation:** Runs I2C at `200 kHz` with an active `6 ms` hardware TWI timeout (`Wire.setWireTimeout(6000, true)`), `0x3C` presence probe, and automatic 9-clock I2C bus recovery so transient breadboard I2C glitches can never lock up the Leonardo. Below the `STATIC WIND` header, displays a large bold 2X `X11fixed7x14B` readout (`OFF` or `<N>%`) alongside a `PROGMEM` 28×28 rotating fan blade icon (static idle icon at `OFF` / `0%`, spinning clockwise with speed-scaled cadence from `500 ms` at `1%` down to `60 ms` at `100%`). Uses sliced partial redraws (one changed character or one 28-byte icon page per `loop()` without `clear()`) capped to `<= ~16.7 Hz` (`60 ms`) so KY-040 quadrature polling never drops edges.
- **Status LED Behavior:**
  - Startup performs a **250 ms** sanity blink on `A0` (Red) and `A1` (Blue), then both LEDs start **OFF**.
  - **LED 1 / Red (`A0`):** Toggled ON/OFF on each debounced press edge of **Encoder #1 `SW` (`D9`)** (while still sending momentary USB HID Button 4).
  - **LED 2 / Blue (`A1`):** Illuminates whenever `fanSpeedPct > 0` (via Encoder #2 rotation, Encoder #2 `SW` unmute, or serial `FAN:1..100`) and turns **OFF** whenever fan speed reaches `0%` (`OFF` on OLED — via Encoder #2 `SW` mute, rotating down to `0%`, or serial `FAN:OFF`/`FAN:0`).
  - **Buttons 1 & 2 (`D4`, `D5`):** Pure momentary USB HID Buttons 1 & 2.

## Repository Structure

```text
iracing-button-box/
├── AGENTS.md                                       # Local/review workflow & engineering rules
├── README.md
├── docs/
│   ├── assets/
│   │   └── enclosure-render.png                    # 3D CAD enclosure render
│   └── pinout.md                                   # Complete hardware pinout, latches & HID map
└── firmware/
    └── iracing_button_box_proto/
        └── iracing_button_box_proto.ino            # Rev 2 Leonardo USB HID + OLED + Fan sketch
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

# Compile with all warnings enabled
& $cli compile --fqbn arduino:avr:leonardo --warnings all firmware/iracing_button_box_proto

# List connected boards / COM ports
& $cli board list

# Upload (replace COMx with detected Leonardo port)
& $cli upload -p COMx --fqbn arduino:avr:leonardo firmware/iracing_button_box_proto
```

## Serial Monitor & Fan Commands (115200 Baud)

Open the Serial Monitor at **115200 baud** (with Newline or CR line ending) to observe boot diagnostics, debounced button presses/releases, LED latch toggles, rotary encoder detents, and to send optional fan speed commands. Boot does **not** block waiting for `Serial`, so the button box works standalone on a sim rig without a terminal attached.

| Command | Action | Response |
| --- | --- | --- |
| `FAN:OFF` | Set fan speed to `0%` (`OFF`) | `FAN:OFF` (when changed) |
| `FAN:0`..`FAN:100` | Set fan speed to exact integer percentage (`0`..`100`) | `FAN:OFF` (for `0`) or `FAN:<N>` (when changed) |
| `FAN:?` | Query current fan speed | `FAN:OFF` or `FAN:<N>` |

### SimHub Live Sync Setup (Custom Serial Device)

To keep the OLED and Blue LED (`A1`) locked to SimHub's live **Static wind** output with zero drift:

1. In SimHub's bottom-left sidebar, click **Add/remove features** and enable **Custom serial devices**.
2. In **ShakeIt Wind → Effects Profile → Static wind**, check **Export output value as a property** (e.g., `Custom_StaticWind` → exports `ShakeITMotorsV3Plugin.Export.Custom_StaticWind.All`).
3. Under **Custom serial devices → Add new device**, select your Leonardo port (e.g., `COM6`), set **115200 baud** with **DTR enabled**, and add an **Update message** using **JavaScript**:
   ```javascript
   var v = Math.round($prop('ShakeITMotorsV3Plugin.Export.Custom_StaticWind.All') || 0);
   if (v <= 0) return 'FAN:OFF\n';
   if (v > 100) v = 100;
   return 'FAN:' + v + '\n';
   ```
4. Enable the device — the top-right `SYNC` badge appears alongside `STATIC WIND`, and the OLED readout, spinning fan icon, and Blue LED (`A1`) now track SimHub's exact wind output and mute state (temporarily disable the device in SimHub before re-flashing the Leonardo over USB).
