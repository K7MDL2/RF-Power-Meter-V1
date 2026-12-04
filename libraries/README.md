# Vendored Arduino Libraries

This directory contains pinned copies of all non-core Arduino libraries required
to build the Teensy 4.1 wattmeter and rotator firmware offline without depending
on an external `Documents\Arduino\libraries` folder:

- `ADS1115_WE` (v1.5.5) — 16-bit I2C ADC driver for RF forward/reflected power
  and temperature.
- `QNEthernet` (v0.37.0) — lwIP-based non-blocking Ethernet library for Teensy
  4.1 (replaces `NativeEthernet`/`FNET`).
- `WDT_T4` (v0.1) — Teensy 4.x internal watchdog timer library.
- `ITEADLIB_Arduino_Nextion_patched` — Patched Nextion display library.

The in-repository `RFPM_Recovery` library lives at the repository root
(`RFPM_Recovery/`). All other libraries (`EEPROM`, `LittleFS`, `Wire`, `SPI`,
`SD`, `SdFat`, `SoftwareSerial`) are bundled with the Teensyduino `teensy:avr`
core (`1.62.0`).

Use `build_firmware.ps1` (which sets `ARDUINO_DIRECTORIES_USER` to the repo
root) to guarantee reproducible builds using only these vendored libraries.
