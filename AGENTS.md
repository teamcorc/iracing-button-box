# iRacing Button Box — Agent & Engineering Rules

Adopted from sibling repo conventions (`ir-button-box/AGENTS.md` and global `Engineering-Skills`).

## Workflow Roles
- **Local Workstation Execution (Antigravity):** Maintain the Git repository, docs, Arduino libraries/toolchain, firmware compilation, Flash/SRAM reporting, COM port detection, flashing (with owner confirmation), and serial monitoring.
- **Architecture & Review (Gemini):** Pin-mapping oversight, firmware architecture, code review, and troubleshooting based on build reports and serial output.

## Engineering Principles
- **Keep it simple and practical:** Prioritize reliable USB HID controls in iRacing, clean maintainability, and straightforward hardware expansion on the Leonardo R3 (ATmega32U4).
- **Stay within ATmega32U4 memory limits:** Prefer lightweight libraries (e.g., `SSD1306AsciiWire` over full-frame-buffer OLED libraries), `F()` macro for constant strings where helpful, and minimal SRAM allocation.
- **Separate facts from assumptions:** Clearly report exact compiler Flash/SRAM usage, detected COM ports, and verified hardware behavior vs. unverified bench assumptions.
- **Hardware & Git safety:**
  - Keep build outputs, temp files, and local secrets untracked (`.gitignore`).
  - Make small, logical commits on `main`.
  - Confirm the target COM port with the owner before flashing if multiple ports appear or before overwriting an active device.
  - Keep diagnostic output non-blocking (`Serial` must never block boot if USB serial monitor is closed).
