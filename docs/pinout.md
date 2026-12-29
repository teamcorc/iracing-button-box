# Hardware Pinout & Wiring Guide

**MCU:** Siyeenove Leonardo R3 (ATmega32U4, native USB HID)  
**Carrier:** ElectroCookie Solderable Breadboard

## Complete Pin Map

| Pin | Function | Component | Wiring Notes |
| --- | --- | --- | --- |
| **D2** | I2C `SDA` | 0.96" OLED (SSD1306, 128x64, `0x3C`) | Hardware I2C SDA on ATmega32U4 (`Wire`) |
| **D3** | I2C `SCL` | 0.96" OLED (SSD1306, 128x64, `0x3C`) | Hardware I2C SCL on ATmega32U4 (`Wire`) |
| **D4** | Button 1 | 7mm Momentary Push Button #1 | `INPUT_PULLUP`; other leg to `GND` |
| **D5** | Button 2 | 7mm Momentary Push Button #2 | `INPUT_PULLUP`; other leg to `GND` |
| **D6** | Button 3 | 12mm Momentary Push Button | `INPUT_PULLUP`; other leg to `GND` |
| **D7** | Encoder 1 `CLK` | KY-040 Rotary Encoder #1 | Phase A (`INPUT_PULLUP`) |
| **D8** | Encoder 1 `DT` | KY-040 Rotary Encoder #1 | Phase B (`INPUT_PULLUP`) |
| **D9** | Encoder 1 `SW` | KY-040 Rotary Encoder #1 Push Switch | `INPUT_PULLUP` (closes to `GND` on press) |
| **D10** | Encoder 2 `CLK` | KY-040 Rotary Encoder #2 | Phase A (`INPUT_PULLUP`) |
| **D11** | Encoder 2 `DT` | KY-040 Rotary Encoder #2 | Phase B (`INPUT_PULLUP`) |
| **D12** | Encoder 2 `SW` | KY-040 Rotary Encoder #2 Push Switch | `INPUT_PULLUP` (closes to `GND` on press) |
| **A0** | LED 1 Anode | 5mm Standard LED #1 | Anode -> `A0`; Cathode -> series resistor -> `GND` |
| **A1** | LED 2 Anode | 5mm Standard LED #2 | Anode -> `A1`; Cathode -> series resistor -> `GND` |
| **5V** | Power Rail | OLED `VCC`, Encoder 1 `+`, Encoder 2 `+` | Shared 5V rail on breadboard |
| **GND** | Ground Rail | OLED `GND`, Encoders `GND`, Button returns, LED cathodes | Shared GND rail on breadboard |

## Pull-Up & Series Resistor Notes

- **No external 10kΩ pull-up resistors are needed** for the three momentary push buttons (`D4`, `D5`, `D6`) or the two KY-040 `SW` push pins (`D9`, `D12`): firmware enables the ATmega32U4 internal pull-up resistors (`INPUT_PULLUP`), so switches read `HIGH` at rest and `LOW` when pressed.
- **KY-040 `CLK` / `DT` pull-ups:** Most KY-040 breakout boards include onboard 10kΩ pull-ups to `+5V`. Firmware also enables `INPUT_PULLUP` on `D7`/`D8`/`D10`/`D11` as a safe fallback for modules with unpopulated pull-up pads.
- **LED Series Resistors (`A0`, `A1`):**
  - Use **220Ω** series resistors from each LED cathode to `GND` (recommended general default: ~12–14 mA at 5V for typical 2.0–2.2V LEDs, well within ATmega32U4 pin limits).
  - Use **330Ω** series resistors instead if using extra-bright red, yellow, or orange LEDs to keep brightness comfortable in a dark sim rig (~8–9 mA).
  - *Available resistor stock:* `10Ω`, `100Ω`, `220Ω`, `330Ω`, `1kΩ`, `2kΩ`, `5.1kΩ`, `10kΩ`, `100kΩ`, `1MΩ`.

## USB HID Virtual Button Mapping (9 Buttons)

The Leonardo enumerates as a native USB HID Gamepad with **9 buttons** and **0 axes / 0 hat switches** for clean binding in iRacing:

| HID Button (0-based in sketch) | Windows / iRacing Button # | Physical Control | Behavior |
| --- | --- | --- | --- |
| `0` | Button 1 | 7mm Push Button #1 (`D4`) | Momentary (held while pressed) |
| `1` | Button 2 | 7mm Push Button #2 (`D5`) | Momentary (held while pressed) |
| `2` | Button 3 | 12mm Push Button (`D6`) | Momentary (held while pressed) |
| `3` | Button 4 | KY-040 Encoder #1 `SW` (`D9`) | Momentary (held while pressed) |
| `4` | Button 5 | KY-040 Encoder #2 `SW` (`D12`) | Momentary (held while pressed) |
| `5` | Button 6 | KY-040 Encoder #1 **CW** (`D7`/`D8`) | 50 ms pulse per detent |
| `6` | Button 7 | KY-040 Encoder #1 **CCW** (`D7`/`D8`) | 50 ms pulse per detent |
| `7` | Button 8 | KY-040 Encoder #2 **CW** (`D10`/`D11`) | 50 ms pulse per detent |
| `8` | Button 9 | KY-040 Encoder #2 **CCW** (`D10`/`D11`) | 50 ms pulse per detent |

## LED Behavior (Prototype Baseline)

- **Startup sanity check:** Both LEDs (`A0`, `A1`) blink on once (~250 ms) during `setup()` so wiring polarity and solder joints can be verified immediately at power-on.
- **Runtime:**
  - `LED 1 (A0)` stays solid **ON** as a power/ready indicator.
  - `LED 2 (A1)` mirrors active button/encoder input activity (lights whenever any push button, encoder switch, or encoder HID pulse is active).
