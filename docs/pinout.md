# Hardware Pinout & Wiring Guide

**MCU:** Siyeenove Leonardo R3 (ATmega32U4, native USB HID)  
**Carrier:** ElectroCookie Solderable Breadboard

## Complete Pin Map

| Pin | Function | Component | Wiring Notes |
| --- | --- | --- | --- |
| **D2** | I2C `SDA` | 0.96" OLED (SSD1306, 128x64, `0x3C`) | Hardware I2C SDA on ATmega32U4 (`Wire`, 200 kHz) |
| **D3** | I2C `SCL` | 0.96" OLED (SSD1306, 128x64, `0x3C`) | Hardware I2C SCL on ATmega32U4 (`Wire`, 200 kHz) |
| **D4** | Button 1 | 7mm Momentary Push Button #1 | `INPUT_PULLUP`; other leg to `GND` (HID #1) |
| **D5** | Button 2 | 7mm Momentary Push Button #2 | `INPUT_PULLUP`; other leg to `GND` (HID #2) |
| **D6** | Button 3 *(Deferred)* | 12mm Momentary Push Button | `INPUT_PULLUP`; other leg to `GND` (deferred on Rev 2 build; kept in HID map as #3) |
| **D7** | Encoder 1 `CLK` | KY-040 Rotary Encoder #1 | Phase A (`INPUT_PULLUP`) |
| **D8** | Encoder 1 `DT` | KY-040 Rotary Encoder #1 | Phase B (`INPUT_PULLUP`) |
| **D9** | Encoder 1 `SW` | KY-040 Rotary Encoder #1 Push Switch | `INPUT_PULLUP` (HID #4 + toggles Red LED `A0`) |
| **D10** | Encoder 2 `CLK` | KY-040 Rotary Encoder #2 | Phase A (`INPUT_PULLUP`; Fan Speed +/-5% + HID #8/#9) |
| **D11** | Encoder 2 `DT` | KY-040 Rotary Encoder #2 | Phase B (`INPUT_PULLUP`; Fan Speed +/-5% + HID #8/#9) |
| **D12** | Encoder 2 `SW` | KY-040 Rotary Encoder #2 Push Switch | `INPUT_PULLUP` (Fan mute/unmute toggle + HID #5) |
| **D13** | Fan PWM *(Reserved)* | Future Fan Driver Hardware | Reserved as `PIN_FAN_PWM_RESERVED = 13` (not driven in Rev 2) |
| **A0** | Red LED Anode | 5mm Standard Red LED | Anode -> `A0`; Cathode -> series resistor -> `GND` (latched by Encoder 1 `SW` `D9`) |
| **A1** | Blue LED Anode | 5mm Standard Blue LED | Anode -> `A1`; Cathode -> series resistor -> `GND` (ON whenever `fanSpeedPct > 0`, OFF at `0%`) |
| **5V** | Power Rail | OLED `VCC`, Encoder 1 `+`, Encoder 2 `+` | Shared 5V rail on breadboard (OLED module has onboard `662K` 3.3V regulator) |
| **GND** | Ground Rail | OLED `GND`, Encoders `GND`, Button returns, LED cathodes | Shared GND rail on breadboard |

## Pull-Up, Power & Series Resistor Notes

- **OLED Power (`5V` rail with `662K` 3.3V regulator):** The 0.96" SSD1306 OLED module includes an onboard `662K` 3.3V LDO regulator, so its `VCC` pin is powered safely from the shared **5V rail** while keeping its internal logic regulated at 3.3V.
- **No external 10kΩ pull-up resistors are needed** for the push buttons (`D4`, `D5`, deferred `D6`) or the two KY-040 `SW` push pins (`D9`, `D12`): firmware enables the ATmega32U4 internal pull-up resistors (`INPUT_PULLUP`), so switches read `HIGH` at rest (including an unpopulated `D6`) and `LOW` when pressed.
- **KY-040 `CLK` / `DT` pull-ups:** Most KY-040 breakout boards include onboard 10kΩ pull-ups to `+5V`. Firmware also enables `INPUT_PULLUP` on `D7`/`D8`/`D10`/`D11` as a safe fallback for modules with unpopulated pull-up pads.
- **LED Series Resistors (`A0` Red, `A1` Blue):**
  - Use **220Ω** series resistors from each LED cathode to `GND` (recommended general default: ~12–14 mA at 5V for typical 2.0–2.2V LEDs, well within ATmega32U4 pin limits).
  - Use **330Ω** series resistors instead if using extra-bright red, yellow, or orange LEDs to keep brightness comfortable in a dark sim rig (~8–9 mA).
  - *Available resistor stock:* `10Ω`, `100Ω`, `220Ω`, `330Ω`, `1kΩ`, `2kΩ`, `5.1kΩ`, `10kΩ`, `100kΩ`, `1MΩ`.
- **Reserved / Deferred Pins:**
  - `D13` (`PIN_FAN_PWM_RESERVED = 13`) is reserved for future PWM fan driver hardware (e.g., MOSFET / 4-pin PWM fan control) and is not assigned to any button or indicator.
  - `D6` (Button 3, 12mm momentary) is deferred in the Rev 2 hardware build but remains mapped as HID Button 3 with `INPUT_PULLUP` so `joy.cpl` and iRacing bindings never shift.

## USB HID Virtual Button Mapping (9 Buttons)

The Leonardo enumerates as a native USB HID Gamepad with **9 buttons** and **0 axes / 0 hat switches** for clean binding in iRacing:

| HID Button (0-based in sketch) | Windows / iRacing Button # | Physical Control | Behavior |
| --- | --- | --- | --- |
| `0` | Button 1 | 7mm Push Button #1 (`D4`) | Momentary (held while pressed) |
| `1` | Button 2 | 7mm Push Button #2 (`D5`) | Momentary (held while pressed) |
| `2` | Button 3 | 12mm Push Button (`D6`, *deferred*) | Momentary (idle `HIGH` via `INPUT_PULLUP` until populated) |
| `3` | Button 4 | KY-040 Encoder #1 `SW` (`D9`) | Momentary HID + toggles Red LED (`A0`) latch on press edge |
| `4` | Button 5 | KY-040 Encoder #2 `SW` (`D12`) | Momentary HID* + mutes/unmutes fan (`OFF` ↔ last speed); Blue LED (`A1`) tracks fan > 0% |
| `5` | Button 6 | KY-040 Encoder #1 **CW** (`D7`/`D8`) | 50 ms pulse per detent |
| `6` | Button 7 | KY-040 Encoder #1 **CCW** (`D7`/`D8`) | 50 ms pulse per detent |
| `7` | Button 8 | KY-040 Encoder #2 **CW** (`D10`/`D11`) | 50 ms pulse per detent* + fan speed `+5%` (clamped `0..100`) |
| `8` | Button 9 | KY-040 Encoder #2 **CCW** (`D10`/`D11`) | 50 ms pulse per detent* + fan speed `-5%` (clamped `0..100`) |

*\*Encoder #2 HID buttons (`SW` = Button 5, `CW` = Button 8, `CCW` = Button 9) remain active by default (`FAN_ENC_SUPPRESS_HID = 0`). Define `#define FAN_ENC_SUPPRESS_HID 1` to suppress Encoder #2 HID reports while keeping local fan control active.*

## LED Behavior (Rev 2)

- **Startup sanity check:** Both LEDs (`A0` Red, `A1` Blue) blink **ON** for **250 ms** during `setup()` so wiring polarity and solder joints can be verified immediately at power-on, then **both start OFF**.
- **Runtime:**
  - **Red LED (`A0`):** Each debounced press edge of **Encoder #1 `SW` (`D9`)** toggles `redLedLatched` ON/OFF while still reporting momentary USB HID Button 4.
  - **Blue LED (`A1`):** Active fan-running indicator — **ON** whenever `fanSpeedPct > 0` (via Encoder #2 rotation, Encoder #2 `SW` unmute, or serial `FAN:1..100`) and **OFF** whenever `fanSpeedPct == 0` (OLED displays `OFF`, via Encoder #2 `SW` mute, rotating down to `0%`, or serial `FAN:OFF` / `FAN:0`).
  - **Buttons 1 & 2 (`D4`, `D5`):** Report as pure momentary USB HID Buttons 1 & 2.

## Serial Command Syntax (115200 Baud)

The firmware runs a non-blocking line parser on USB `Serial` (`115200` baud, CR or LF terminated, case-insensitive) that accepts:

- `FAN:OFF` — sets `fanSpeedPct = 0` (`OFF`), updates the OLED/Blue LED, and enters host-synced mode (shows the top-right `SYNC` badge next to `STATIC WIND`).
- `FAN:0` .. `FAN:100` — sets `fanSpeedPct` to the requested integer percentage (`0..100`), updates the OLED/Blue LED, and enters host-synced mode (shows `SYNC`).
- `FAN:?` — queries current fan state without changing it; replies `FAN:OFF` or `FAN:<N>`.
- **Host-synced mode (`Serial.dtr()`):** Requires the host to assert `DTR` (checked via `Serial.dtr()`, avoiding Windows `usbser.sys` latched-`RTS` issues). While `DTR` stays asserted after receiving a `FAN:*` update (e.g., from SimHub's *Custom serial devices* plugin), Encoder #2 still emits HID buttons (`B04`/`B07`/`B08`) to the host without locally fighting the host-reported value; dropping `DTR` (disabling/closing the serial port) clears `SYNC` and restores standalone local control automatically. Bottom OLED `SER:` / `HID:` status rows are omitted in favor of the larger `2X` value readout and 28×28 fan graphic.
