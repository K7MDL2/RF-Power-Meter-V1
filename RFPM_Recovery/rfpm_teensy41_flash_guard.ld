/* Supplemental to the Teensy 4.1 core linker script, not a replacement. */
_rfpm_recovery_flash_limit = 0x740000;
ASSERT(_flashimagelen <= _rfpm_recovery_flash_limit,
       "Firmware overlaps the RFPM recovery image or journal regions")
