# firmware/ — ESP32 code (PlatformIO)

Open **this folder** (`firmware/`) in VS Code with the PlatformIO extension.

- `platformio.ini` — board, framework, libraries
- `include/config.h` — pins and fixed hardware numbers
- `src/` — tasks: balance (500 Hz), arm, safety, web page + console
- `lib/zav_core/` — filters, PID, balance controller, arm kinematics, CoM model (no hardware code)
- `test/` — unit tests and a balance simulation

Build: `pio run` · Upload: `pio run -t upload` · Serial: `pio device monitor` · Tests: `pio test -e native`

Board: ESP32 DevKit V1 (WROOM-32), env `esp32dev`. Full guide: [`../docs/FIRMWARE.md`](../docs/FIRMWARE.md).

**Not tested on hardware yet.**

**License:** MIT (see `../LICENSE`).
