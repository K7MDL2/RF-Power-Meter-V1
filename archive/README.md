# Archived Prototypes & Bench Backups

Files in this directory were moved out of the active source folders because they
are superseded prototypes or local bench-testing backup captures:

- `usb_recovery_prototypes/` — Unintegrated USB-only recovery line-framing,
  epoch-bound session, and status prototypes (`RFPM_USBRecovery*.h` and host
  tests) superseded by the versioned LittleFS + UDP maintenance workflow.
- `full_before_backup_prototype/` — Unintegrated 4,284-byte full-EEPROM
  before-image backup test from the superseded EEPROM restore approach.
- `bench_backups/` — Local JSON/TXT hardware backup and synthetic test captures
  collected during v3.1 rotator and wattmeter bench testing (gitignored `*.json`
  files are preserved here rather than deleted).
- `legacy_Desktop_App/` — Former pre-unification `Desktop_App/` copy replaced
  by the unified profile-based `Desktop_App/` (formerly `Desktop_App_190/`).
- `legacy_lib_esp32_m5stack/` — Former top-level `lib/` folder containing old
  ESP32/M5Stack v1.0 libraries (`EEPROM`, `esp32`, `M5Stack`), archived so
  `libraries/` is the single vendored Teensy 4.1 library folder.
