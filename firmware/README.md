# firmware/ — ESP32-S3 code (PlatformIO)

Open **this folder** (`firmware/`) in VS Code with the PlatformIO extension.

- `platformio.ini` — board, framework, libraries
- `src/main.cpp` — entry point (`setup()` + `loop()`)
- `include/config.h` — pins and tuning numbers in ONE place
- `lib/` — our own modules later (imu, balance, arm)
- `test/` — unit tests

Build: `pio run` · Upload: `pio run -t upload` · Serial: `pio device monitor`

Boards: `esp32dev` (plain ESP32, default, for bench tests) and `esp32-s3` (final robot). Switch with `-e esp32-s3`.

**License:** MIT (see `../LICENSE`).
